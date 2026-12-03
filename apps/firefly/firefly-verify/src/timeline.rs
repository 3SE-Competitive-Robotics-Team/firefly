use super::{Event, FlightEvidence, Report, Value, Vec3};
use firefly_mission::Arrival;
use serde::Deserialize;
use std::collections::BTreeMap;
#[derive(Clone)]
pub(super) struct Phase {
    pub timestamp: f64,
    pub goal: Option<Vec3>,
    pub index: Option<u64>,
}
pub(super) struct Leg {
    pub travel: Phase,
    pub hold: Option<Phase>,
    pub following: Phase,
}
pub(super) struct Timeline {
    pub settings: Value,
    pub home: Value,
    pub start: f64,
    pub phases: BTreeMap<&'static str, Phase>,
    pub legs: Vec<Leg>,
}

pub(super) fn vec3(v: &Value) -> Option<Vec3> {
    let [x, y, z] = v.as_array()?.as_slice() else {
        return None;
    };
    Some(Vec3::new(x.as_f64()?, y.as_f64()?, z.as_f64()?))
}

pub(super) fn number(v: &Value) -> f64 {
    v.as_f64().unwrap_or(f64::NAN)
}

pub(super) fn rows<'a>(events: &'a [Event], kind: &'a str) -> impl Iterator<Item = &'a Event> {
    events.iter().filter(move |(_, row)| row["kind"] == kind)
}

fn report_interruption(observed: &[&Event], name: &str, last: &Value, report: &mut Report) {
    let terminal_reason = last["reason"].as_str().unwrap_or("reason missing");
    let mut failure = format!("mission ended in {name}: {terminal_reason}");
    if let Some((timestamp, phase)) = observed
        .iter()
        .copied()
        .find(|(_, phase)| phase["reason"].as_str().is_some_and(|s| !s.is_empty()))
    {
        report.metrics.insert(
            "first_reported_reason".into(),
            super::json!({
                "timestamp": timestamp,
                "phase": phase["name"],
                "reason": phase["reason"],
            }),
        );
        if let (Some(stage), Some(reason)) = (phase["name"].as_str(), phase["reason"].as_str())
            && reason != terminal_reason
        {
            failure = format!("first reported in {stage}: {reason}; {failure}");
        }
    }
    report.check(false, failure);
}

type PhaseLayout = Vec<(firefly_mission::Phase, Option<&'static str>)>;
fn pad_layout(arrivals: &[Arrival], flight: bool, split_return: bool) -> PhaseLayout {
    use firefly_mission::Phase::{
        Arm, Complete, Dwell, Flight, Ground, PadApproach, PadLand, PadTakeoff, Return,
        SensingInit, Takeoff, WaypointStop,
    };
    let mut layout = vec![
        (Arm, None),
        (Takeoff, Some("takeoff")),
        (PadTakeoff, None),
        (SensingInit, Some("sensing")),
    ];
    if flight {
        if arrivals.is_empty() {
            layout.push((Flight, Some("flight")));
        }
        for arrival in arrivals {
            layout.push((Flight, Some("waypoint")));
            if *arrival == Arrival::Stop {
                layout.push((WaypointStop, None));
                layout.push((Dwell, Some("waypoint_hover")));
            }
        }
    }
    if split_return {
        layout.push((Return, Some("return")));
    }
    layout.extend([
        (PadApproach, Some("pad_approach")),
        (PadLand, Some("land")),
        (Ground, None),
        (Complete, Some("complete")),
    ]);
    layout
}

fn pad_windows(
    observed: &mut Vec<&Event>,
    arrivals: &[Arrival],
    home: &mut Value,
    report: &mut Report,
) -> PhaseLayout {
    let durations: Vec<_> = observed
        .windows(2)
        .map(|pair| super::json!({"phase": pair[0].1["name"], "seconds": pair[1].0 - pair[0].0}))
        .collect();
    report
        .metrics
        .insert("phase_durations_s".into(), super::json!(durations));
    let flight = observed.iter().find(|e| e.1["name"] == "flight");
    if let Some((_, event)) = flight {
        *home = event["home"].clone();
    }
    let flew = flight.is_some();
    let mut sensing = false;
    observed.retain(|e| match e.1["name"].as_str() {
        Some("sensing_init") => !std::mem::replace(&mut sensing, true),
        Some("sensing_timeout") => false,
        _ => true,
    });
    report.check(
        flew,
        if sensing {
            "mission entered sensing initialization but never entered flight"
        } else {
            "mission never entered sensing initialization or flight"
        },
    );
    let split_return = observed.iter().any(|e| e.1["name"] == "return");
    pad_layout(arrivals, flew, split_return)
}

fn check_handovers(events: &[Event], phases: &BTreeMap<&str, Phase>, report: &mut Report) {
    if !phases.contains_key("return") {
        report.check(false, "missing odom return phase before Pad approach");
        return;
    }
    let handovers: Vec<_> = rows(events, "handover").collect();
    let [out, out_ack, back, back_ack] = handovers.as_slice() else {
        report.check(false, "missing or duplicate Pad handover events");
        return;
    };
    let ordered = [
        (*out, "to_odom", "requested"),
        (*out_ack, "to_odom", "confirmed"),
        (*back, "to_pad", "requested"),
        (*back_ack, "to_pad", "confirmed"),
    ];
    let same_command = back.1["command_timestamp"].as_f64().is_some()
        && back.1["command_timestamp"] == back_ack.1["command_timestamp"];
    let consumed_goal = number(&out.1["goal_timestamp"]);
    report.check(
        consumed_goal.is_finite()
            && consumed_goal > 0.
            && out_ack.1["goal_timestamp"] == out.1["goal_timestamp"],
        "Pilot did not confirm consuming the checked odom goal",
    );
    report.check(
        ordered.iter().all(|(event, direction, stage)| {
            event.1["direction"] == *direction && event.1["stage"] == *stage
        }) && phases["sensing"].timestamp <= out.0
            && out.0 <= out_ack.0
            && out_ack.0 <= phases["return"].timestamp
            && phases["pad_approach"].timestamp <= back.0
            && back.0 < back_ack.0
            && back_ack.0 <= phases["land"].timestamp
            && same_command,
        "Pad lease requests and FC confirmations are inconsistent with phase boundaries",
    );
    let separation =
        (number(&back.1["odom_sample_timestamp"]) - number(&back.1["pad_sample_timestamp"])).abs();
    report.check(
        separation <= 0.05 && (0.0..0.2).contains(&number(&back.1["height_error_m"])),
        "return VIO and Pad heights lack a valid paired measurement",
    );
}

fn layout(round: bool, precision: bool, arrivals: &[Arrival]) -> PhaseLayout {
    use firefly_mission::Phase::{
        Acquire, Arm, Complete, Dwell, Ground, Hold, Hover, Land, Navigate, Takeoff,
    };
    let mut layout = vec![(Arm, None), (Takeoff, Some("takeoff")), (Hover, None)];
    if round {
        for arrival in arrivals {
            layout.push((Navigate, Some("waypoint")));
            if *arrival == Arrival::Stop {
                layout.push((Hold, None));
                layout.push((Dwell, Some("waypoint_hover")));
            }
        }
        layout.push((Navigate, Some("return")));
        layout.extend([(Hold, None), (Dwell, None)]);
    }
    if precision {
        layout.push((Acquire, Some("acquire")));
    }
    layout.push((Land, Some("land")));
    layout.push((Ground, None));
    layout.push((Complete, Some("complete")));
    layout
}

fn observed_windows(
    layout: PhaseLayout,
    observed: &[&Event],
    arrivals: &[Arrival],
    report: &mut Report,
) -> Option<Vec<(&'static str, Phase)>> {
    use firefly_mission::Phase::{Dwell, Flight, Hold, Navigate, WaypointStop};
    if layout.len() != observed.len()
        || !layout.iter().zip(observed).all(|((name, _), e)| {
            firefly_mission::Phase::deserialize(&e.1["name"]).ok() == Some(*name)
        })
    {
        report.check(
            false,
            "mission phase sequence is incomplete or out of order",
        );
        return None;
    }
    let mut windows = Vec::new();
    let mut cursor = 0;
    for ((name, key), (stamp, row)) in layout.into_iter().zip(observed) {
        let p = Phase {
            timestamp: *stamp,
            index: row["index"].as_u64(),
            goal: vec3(&row["goal"]),
        };
        if matches!(name, Flight | Navigate | Hold | WaypointStop | Dwell) {
            report.check(
                p.index == Some(cursor as u64),
                "phase refers to the wrong waypoint",
            );
            if name == Dwell
                || (matches!(name, Navigate | Flight)
                    && arrivals.get(cursor) == Some(&Arrival::Pass))
            {
                cursor += 1;
            }
        }
        if let Some(key) = key {
            windows.push((key, p));
        }
    }
    Some(windows)
}

fn waypoint_legs(
    timeline: &Timeline,
    planned: &[&Event],
    arrivals: &[Arrival],
    windows: &[Phase],
    report: &mut Report,
) -> Option<Vec<Leg>> {
    let settings = &timeline.settings;
    let home = &timeline.home;
    let count = settings["waypoint_count"].as_u64();
    let start = timeline.start;
    let phases = &timeline.phases;
    let mut legs = Vec::new();
    report.check(
        planned.len() as u64 == count?
            && planned
                .iter()
                .enumerate()
                .all(|(i, e)| e.1["index"].as_u64() == Some(i as u64)),
        "ordered waypoint declarations are missing or duplicated",
    );
    if planned.len() as u64 != count? {
        return None;
    }
    let origin = vec3(&home["position"]);
    let altitude = number(&settings["altitude"]);
    let mut cursor = if phases.contains_key("pad_approach") {
        2
    } else {
        1
    };
    for ((i, (stamp, w)), arrival) in planned.iter().enumerate().zip(arrivals) {
        let travel = windows[cursor].clone();
        cursor += 1;
        let hold = if *arrival == Arrival::Stop {
            cursor += 1;
            Some(windows[cursor - 1].clone())
        } else {
            None
        };
        let goal = match w["offset"].as_array().map(Vec::as_slice) {
            Some([x, y]) => Some(Vec3::new(number(x), number(y), altitude)),
            _ => vec3(&w["offset"]),
        };
        let ceiling = 3.3;
        report.check(
            goal.is_some_and(|v| v.iter().all(|x| x.is_finite()) && (0.5..=ceiling).contains(&v.z)),
            "invalid declared waypoint offset",
        );
        let target = origin.zip(goal).map(|(p, v)| p + v);
        let matches = |p: &Phase| p.index == Some(i as u64) && target.is_some() && p.goal == target;
        report.check(
            *stamp <= start && matches(&travel) && hold.as_ref().is_none_or(matches),
            format!("waypoint {i}: phase identity/goal differs from the declared route"),
        );
        legs.push(Leg {
            travel,
            hold,
            following: windows[cursor].clone(),
        });
    }
    let offset = &settings["return_offset"];
    let dest = origin.map(|o| o + Vec3::new(number(&offset[0]), number(&offset[1]), altitude));
    report.check(
        dest.is_some() && dest == phases["return"].goal,
        "return goal differs from the takeoff-frame approach point",
    );
    Some(legs)
}

impl Timeline {
    pub fn end(&self) -> f64 {
        self.phases["complete"].timestamp
    }
    pub fn read(data: &FlightEvidence<'_>, report: &mut Report) -> Option<Self> {
        let settings: Vec<_> = rows(data.events, "settings").collect();
        let homes: Vec<_> = rows(data.events, "home").collect();
        report.check(
            data.source.recording_complete,
            "Mimir did not confirm complete recording integrity",
        );
        report.check(
            settings.len() == 1 && homes.len() == 1,
            "one settings event and one takeoff-frame anchor required",
        );
        report.check(
            rows(data.events, "failure").next().is_none(),
            "mission reported a failure",
        );
        let mut settings = settings.first()?.1.clone();
        let (start, mut home) = (*homes.first()?).clone();
        let round = settings["mission"] == "roundtrip";
        report.check(
            round || settings["mission"] == "hover",
            "unknown mission kind",
        );
        if !report.failures.is_empty() {
            return None;
        }
        let count = settings["waypoint_count"].as_u64();
        report.check(
            if round {
                count.is_some_and(|n| (1..=16).contains(&n))
            } else {
                count == Some(0)
            },
            "invalid waypoint count",
        );
        if !report.failures.is_empty() {
            return None;
        }
        let planned: Vec<_> = rows(data.events, "waypoint").collect();
        let arrivals: Option<Vec<_>> = planned
            .iter()
            .map(|(_, row)| match row.get("arrival") {
                None => Some(Arrival::Stop),
                Some(value @ Value::String(_)) => Arrival::deserialize(value).ok(),
                Some(_) => None,
            })
            .collect();
        let Some(arrivals) = arrivals else {
            report.check(false, "invalid waypoint arrival mode");
            return None;
        };
        let precision = settings["precision_land"] == true;
        let mut observed: Vec<_> = rows(data.events, "phase").collect();
        let pad = observed.iter().any(|e| e.1["name"] == "pad_takeoff");
        if let Some((_, last)) = observed.last()
            && let Some(name @ ("recover" | "needs_operator" | "interrupted")) =
                last["name"].as_str()
        {
            report_interruption(&observed, name, last, report);
            return None;
        }
        if let Some(cfg) = data.source.capture.as_object() {
            settings.as_object_mut()?.extend(cfg.clone());
        }
        let layout = if pad {
            pad_windows(&mut observed, &arrivals, &mut home, report)
        } else {
            layout(round, precision, &arrivals)
        };
        let decoded = observed_windows(layout, &observed, &arrivals, report)?;
        let phases: BTreeMap<_, _> = decoded.iter().cloned().collect();
        if pad && round {
            check_handovers(data.events, &phases, report);
        }
        let windows: Vec<_> = decoded.into_iter().map(|(_, phase)| phase).collect();
        let mut timeline = Self {
            settings,
            home,
            start,
            phases,
            legs: Vec::new(),
        };
        if round && report.failures.is_empty() {
            timeline.legs = waypoint_legs(&timeline, &planned, &arrivals, &windows, report)?;
        }
        report.check(
            windows.windows(2).all(|w| w[1].timestamp > w[0].timestamp),
            "phase timestamps must increase",
        );
        report.failures.is_empty().then_some(timeline)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use serde_json::json;

    #[test]
    fn recovery_and_terminal_reasons_survive_the_same_fc_timestamp() {
        let recovery = (153.74, json!({"name":"recover","reason":"FC left takeoff"}));
        let terminal = (
            153.74,
            json!({"name":"needs_operator","reason":"disarm unconfirmed"}),
        );
        let mut report = Report::default();
        report_interruption(
            &[&recovery, &terminal],
            "needs_operator",
            &terminal.1,
            &mut report,
        );
        assert_eq!(
            report.metrics["first_reported_reason"],
            json!({"timestamp":153.74,"phase":"recover","reason":"FC left takeoff"})
        );
        assert_eq!(
            report.failures,
            [
                "first reported in recover: FC left takeoff; mission ended in needs_operator: disarm unconfirmed"
            ]
        );
    }

    #[test]
    fn missing_flight_phase_reports_whether_sensing_started() {
        let takeoff = (1., json!({"name":"pad_takeoff"}));
        let sensing = (2., json!({"name":"sensing_init"}));
        for (mut phases, expected) in [
            (
                vec![&takeoff],
                "mission never entered sensing initialization or flight",
            ),
            (
                vec![&takeoff, &sensing],
                "mission entered sensing initialization but never entered flight",
            ),
        ] {
            let mut report = Report::default();
            pad_windows(&mut phases, &[], &mut Value::Null, &mut report);
            assert_eq!(report.failures, [expected]);
        }
    }

    #[test]
    fn waypoint_evidence_requires_the_consumed_odom_goal_for_handover() {
        let phases = [
            ("sensing", 1.),
            ("return", 4.),
            ("pad_approach", 5.),
            ("land", 7.),
        ]
        .into_iter()
        .map(|(key, timestamp)| {
            (
                key,
                Phase {
                    timestamp,
                    goal: None,
                    index: None,
                },
            )
        })
        .collect();
        let mut events = vec![
            (
                2.,
                json!({"kind":"handover","direction":"to_odom","stage":"requested","goal_timestamp":42.}),
            ),
            (
                3.,
                json!({"kind":"handover","direction":"to_odom","stage":"confirmed"}),
            ),
            (
                5.5,
                json!({"kind":"handover","direction":"to_pad","stage":"requested","command_timestamp":12.,
                "odom_sample_timestamp":5.5,"pad_sample_timestamp":5.48,"height_error_m":0.08}),
            ),
            (
                6.,
                json!({"kind":"handover","direction":"to_pad","stage":"confirmed","command_timestamp":12.}),
            ),
        ];
        let mut report = Report::default();
        check_handovers(&events, &phases, &mut report);
        assert_eq!(report.failures.len(), 1);
        events[1].1["goal_timestamp"] = json!(41.);
        let mut report = Report::default();
        check_handovers(&events, &phases, &mut report);
        assert_eq!(report.failures.len(), 1);
        events[1].1["goal_timestamp"] = json!(42.);
        let mut report = Report::default();
        check_handovers(&events, &phases, &mut report);
        assert_eq!(report.failures, [] as [String; 0]);
    }
}
