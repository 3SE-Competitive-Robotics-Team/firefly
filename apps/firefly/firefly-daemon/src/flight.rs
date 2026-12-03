use std::time::{Duration, Instant};

use crate::{
    bus::{Bus, nanos, speed},
    events,
    sensing::{Readiness, Sensing},
    supervisor::Action,
};
use firefly_flight::FlightState as Mode;
use firefly_mission::{Arrival, Phase, Plan};
use firefly_pubsub::{
    command::kind,
    fc_status::FcStatusMessage,
    goal::{GoalMessage, PASS, STOP},
    landing::{LandingCommand, LandingStatusMessage, PadAlignmentMessage, PadPhase, PadTarget},
    odom::OdomMessage,
    reference::ReferenceMessage,
};
use nalgebra::{UnitQuaternion, Vector3};
use serde::{Deserialize, Serialize};
use serde_json::json;

/// 起飞段总时限。
const PAD_TAKEOFF_TIMEOUT: Duration = Duration::from_secs(8);
/// 在低位悬停时，给偏离坪心约 15 cm 的 H 留出完整图像边界。
const ACQUISITION_HEIGHT_M: f64 = 0.40;
/// 解锁、上锁与地面确认时限。
const ARM_TIMEOUT: Duration = Duration::from_secs(30);
const DISARM_TIMEOUT: Duration = Duration::from_secs(45);
const GROUND_TIMEOUT: Duration = Duration::from_secs(30);
/// 起飞段航向偏差上限与保持时长。
const PAD_YAW_LIMIT_RAD: f64 = 10_f64 * std::f64::consts::PI / 180.;
const PAD_YAW_ARRIVAL_RAD: f64 = 3_f64 * std::f64::consts::PI / 180.;
const PAD_YAW_HOLD: Duration = Duration::from_secs(1);
/// H 连续不可见的容忍时长；起飞段超时后按当前高度下降。
const H_LOST_HOLD: Duration = Duration::from_secs(1);
const H_LOST_PATIENCE: Duration = Duration::from_secs(3);
/// 感知初始化时限与最多重启次数。
const SENSING_TIMEOUT: Duration = Duration::from_secs(30);
const SENSING_RETRIES: u8 = 2;
/// 返场与降落段时限。
const PAD_APPROACH_TIMEOUT: Duration = Duration::from_secs(30);
const PAD_LAND_TIMEOUT: Duration = Duration::from_secs(45);
/// 标准下降率（m/s）。
const PAD_DESCENT_M_S: f64 = 0.3;
const OPERATOR_CANCELLED: &str = "operator cancelled";

#[derive(Clone, Copy)]
enum Step {
    SendArm,
    AwaitArmed,
    AcquirePad { origin_z: f64, session: u64 },
    PadTakeoff { started: Instant, command: f64 },
    SensingInit { retries: u8, started: Instant },
    AwaitSensing { retries: u8, started: Instant },
    HandoverFlight { after: f64 },
    SensingTimeout { retries: u8 },
    RequestTrack { last_fc_report: Option<u64> },
    Navigate,
    Hover,
    WaypointStop,
    Hold,
    Dwell,
    PadApproach { started: Instant, command: f64 },
    PadLand { started: Instant, command: f64 },
    FinalDescent { session: u64 },
    AwaitDisarm { command: f64 },
    Ground { first: f64, last: FcStatusMessage },
    Recover,
    NeedsOperator,
    Complete,
    Interrupted,
}

impl Step {
    fn request_track(&mut self, mode: Mode, report: u64, stream_ready: bool) -> bool {
        let Self::RequestTrack { last_fc_report } = self else {
            return false;
        };
        match mode {
            Mode::Track => *self = Self::Navigate,
            Mode::Hold if stream_ready && Some(report) != *last_fc_report => {
                *last_fc_report = Some(report);
                return true;
            }
            _ => {}
        }
        false
    }

    fn phase(self) -> Phase {
        match self {
            Self::SendArm | Self::AwaitArmed => Phase::Arm,
            Self::AcquirePad { .. } => Phase::Takeoff,
            Self::PadTakeoff { .. } => Phase::PadTakeoff,
            Self::SensingInit { .. } | Self::AwaitSensing { .. } | Self::HandoverFlight { .. } => {
                Phase::SensingInit
            }
            Self::SensingTimeout { .. } => Phase::SensingTimeout,
            Self::RequestTrack { .. } | Self::Navigate | Self::Hover => Phase::Flight,
            Self::WaypointStop => Phase::WaypointStop,
            Self::Hold => Phase::Hold,
            Self::Dwell => Phase::Dwell,
            Self::PadApproach { .. } => Phase::PadApproach,
            Self::PadLand { .. } | Self::FinalDescent { .. } | Self::AwaitDisarm { .. } => {
                Phase::PadLand
            }
            Self::Ground { .. } => Phase::Ground,
            Self::Recover => Phase::Recover,
            Self::NeedsOperator => Phase::NeedsOperator,
            Self::Complete => Phase::Complete,
            Self::Interrupted => Phase::Interrupted,
        }
    }

    fn timeout(self, dwell: f64) -> Duration {
        Duration::from_secs_f64(match self {
            Self::RequestTrack { .. } | Self::Navigate => 100.,
            Self::Dwell | Self::WaypointStop | Self::Hover => dwell * 2. + 30.,
            _ => 30.,
        })
    }

    fn is_pad(self) -> bool {
        matches!(
            self,
            Self::PadTakeoff { .. }
                | Self::SensingInit { .. }
                | Self::AwaitSensing { .. }
                | Self::SensingTimeout { .. }
                | Self::Hover
                | Self::PadLand { .. }
                | Self::AwaitDisarm { .. }
        )
    }
}

#[derive(Clone, Serialize, Deserialize)]
pub struct Receipt {
    #[serde(flatten)]
    pub mission: Mission,
    pub phase: Phase,
}

#[derive(Clone, Copy, PartialEq, Eq)]
pub enum ServiceStop {
    PadGround,
    Ordinary { deadline: Instant },
}

impl ServiceStop {
    pub fn complete(self, flight: &Flight, bus: &Bus) -> bool {
        match self {
            Self::PadGround => flight.phase().terminal(),
            Self::Ordinary { deadline } => {
                Instant::now() >= deadline
                    || bus
                        .fc
                        .fresh()
                        .is_some_and(|fc| fc.mode == Mode::Land.code())
            }
        }
    }
}

#[derive(Clone, Serialize, Deserialize)]
pub struct Mission {
    pub id: String,
    pub run: String,
    pub plan: Plan,
    pub home: [f64; 3],
    pub home_quaternion: [f64; 4],
    pub session: u64,
    pub waypoint: usize,
    pub flight_number: Option<u64>,
    pub reason: Option<String>,
    pub attention: Option<String>,
}

impl Mission {
    fn offset(&self, i: usize) -> [f64; 3] {
        self.plan
            .waypoints
            .get(i)
            .map_or_else(|| self.plan.return_point(), |w| w.offset)
    }
    pub fn point(&self, i: usize) -> [f64; 3] {
        let offset = self.offset(i);
        std::array::from_fn(|axis| self.home[axis] + offset[axis])
    }
    fn pad_target(&self) -> PadTarget {
        let [x, y, z] = self.plan.pad_hold;
        PadTarget { x, y, z }
    }
}

fn held(since: &mut Option<Instant>, condition: bool, duration: Duration) -> bool {
    if condition {
        since.get_or_insert_with(Instant::now).elapsed() >= duration
    } else {
        *since = None;
        false
    }
}

fn wrap(angle: f64) -> f64 {
    (angle + std::f64::consts::PI).rem_euclid(std::f64::consts::TAU) - std::f64::consts::PI
}

fn yaw_of(quaternion: [f64; 4]) -> Option<f64> {
    if !quaternion.iter().all(|v| v.is_finite()) {
        return None;
    }
    let q = nalgebra::Quaternion::new(quaternion[3], quaternion[0], quaternion[1], quaternion[2]);
    if q.norm_squared() < 1e-6 {
        return None;
    }
    let forward = UnitQuaternion::new_normalize(q) * Vector3::x();
    Some(forward.y.atan2(forward.x))
}

fn pad_phase(status: &LandingStatusMessage) -> Option<PadPhase> {
    PadPhase::from_code(status.phase)
}

fn at_pad(status: &LandingStatusMessage, target: PadTarget, yaw0: Option<f64>) -> bool {
    status.target_visible == 1
        && matches!(
            pad_phase(status),
            Some(PadPhase::TakingOff | PadPhase::Holding)
        )
        && status.lateral_x.hypot(status.lateral_y) <= 0.05
        && (status.height_m - target.z).abs() <= 0.05
        && yaw0.is_some_and(|yaw0| wrap(status.yaw - yaw0).abs() <= PAD_YAW_ARRIVAL_RAD)
}

fn approach_ready(status: &LandingStatusMessage, target: PadTarget) -> bool {
    status.target_visible == 1
        && pad_phase(status) == Some(PadPhase::Holding)
        && (status.height_m - target.z).abs() <= 0.05
        && status.reference_yaw.is_finite()
}

fn rotation_of(alignment: PadAlignmentMessage) -> UnitQuaternion<f64> {
    let [x, y, z, w] = alignment.rotation;
    UnitQuaternion::new_normalize(nalgebra::Quaternion::new(w, x, y, z))
}

fn alignment_from_pair(
    odom: &OdomMessage,
    pad: &OdomMessage,
) -> Option<(PadAlignmentMessage, Vector3<f64>)> {
    let yaw = |p: &OdomMessage| yaw_of([p.quat_x, p.quat_y, p.quat_z, p.quat_w]);
    let position = |p: &OdomMessage| Vector3::new(p.position_x, p.position_y, p.position_z);
    let rotation = UnitQuaternion::from_axis_angle(&Vector3::z_axis(), yaw(pad)? - yaw(odom)?);
    let translation = position(pad) - rotation * position(odom);
    let home = rotation.inverse() * (-translation);
    if !translation.iter().chain(home.iter()).all(|v| v.is_finite()) {
        return None;
    }
    Some((
        PadAlignmentMessage {
            timestamp: odom.timestamp,
            translation: translation.into(),
            rotation: rotation.coords.into(),
        },
        home,
    ))
}

fn references_match(
    alignment: PadAlignmentMessage,
    odom: ReferenceMessage,
    pad: ReferenceMessage,
) -> bool {
    let rotation = rotation_of(alignment);
    let p = Vector3::new(odom.position_x, odom.position_y, odom.position_z);
    let v = Vector3::new(odom.velocity_x, odom.velocity_y, odom.velocity_z);
    let p_pad = Vector3::new(pad.position_x, pad.position_y, pad.position_z);
    let v_pad = Vector3::new(pad.velocity_x, pad.velocity_y, pad.velocity_z);
    let (_, _, yaw) = rotation.euler_angles();
    (odom.timestamp - pad.timestamp).abs() <= 0.1
        && (rotation * p + Vector3::from(alignment.translation) - p_pad).norm() < 0.05
        && (rotation * v - v_pad).norm() < 0.1
        && wrap(odom.yaw + yaw - pad.yaw).abs() <= PAD_YAW_ARRIVAL_RAD
}

fn odom_handover_confirmed(fc: FcStatusMessage, after: f64, goal: f64) -> bool {
    goal > 0.
        && fc.timestamp > after
        && fc.mode == Mode::Track.code()
        && fc.pad_command_timestamp == 0.
        && fc.tracked_odom_goal == goal
}

#[derive(Clone, Copy)]
struct PrearmPreview {
    command: f64,
    previous_session: Option<u64>,
}

#[derive(Default)]
struct ApproachHeight {
    samples: Vec<f64>,
    last_stamp: Option<f64>,
    translation: Option<f64>,
}

impl ApproachHeight {
    fn observe(&mut self, stamp: f64, translation: f64, settled: bool) -> Option<f64> {
        if self.translation.is_some() && !settled {
            self.samples.clear();
            return self.translation;
        }
        if let Some(previous) = self.last_stamp {
            if stamp <= previous {
                return self.translation;
            }
            if stamp - previous > 0.3 {
                self.samples.clear();
            }
        }
        self.last_stamp = Some(stamp);
        self.samples.push(translation);
        if self.samples.len() == 9 {
            self.samples.sort_unstable_by(f64::total_cmp);
            let median = self.samples[4];
            self.samples.clear();
            if self
                .translation
                .is_none_or(|old| (old - median).abs() > 0.05)
            {
                self.translation = Some(median);
            }
        }
        self.translation
    }
}

pub struct Flight {
    pub mission: Mission,
    step: Step,
    entered: Instant,
    sequence: u64,
    since: Option<f64>,
    last_approach_sample: Option<f64>,
    approach_height: ApproachHeight,
    goal: f64,
    pad_yaw0: Option<f64>,
    yaw_since: Option<Instant>,
    lost_since: Option<Instant>,
    sensing: Sensing,
    last_ready_check: Option<(f64, &'static str)>,
    alignment: Option<PadAlignmentMessage>,
    launch: Option<(u64, f64)>,
    prearm_command: Option<PrearmPreview>,
    track_request: Option<u64>,
    pad_abort: Option<f64>,
    return_requested: bool,
}

impl Flight {
    pub fn new(mission: Mission) -> Self {
        Self {
            mission,
            step: Step::SendArm,
            entered: Instant::now(),
            sequence: nanos(),
            since: None,
            last_approach_sample: None,
            approach_height: ApproachHeight::default(),
            goal: 0.,
            pad_yaw0: None,
            yaw_since: None,
            lost_since: None,
            sensing: Sensing::default(),
            last_ready_check: None,
            alignment: None,
            launch: None,
            prearm_command: None,
            track_request: None,
            pad_abort: None,
            return_requested: false,
        }
    }
    pub fn resume(receipt: Receipt) -> Self {
        let had_pad_command = matches!(
            receipt.phase,
            Phase::PadTakeoff
                | Phase::SensingInit
                | Phase::SensingTimeout
                | Phase::PadApproach
                | Phase::PadLand
        ) || (receipt.phase == Phase::Flight
            && receipt.mission.plan.waypoints.is_empty());
        let mut flight = Self::new(receipt.mission);
        if receipt.phase == Phase::NeedsOperator
            || flight.mission.reason.as_deref() == Some(OPERATOR_CANCELLED)
        {
            flight.enter(Step::NeedsOperator);
        } else {
            flight.interrupt("daemon restarted during mission");
        }
        if had_pad_command {
            flight.pad_abort = Some(Self::command_stamp());
        }
        flight
    }
    pub fn phase(&self) -> Phase {
        if !self.mission.plan.waypoints.is_empty()
            && self.mission.waypoint == self.mission.plan.waypoints.len()
            && matches!(
                self.step,
                Step::RequestTrack { .. } | Step::Navigate | Step::WaypointStop | Step::Dwell
            )
        {
            return Phase::Return;
        }
        self.step.phase()
    }
    pub fn airborne_timestamp(&self, bus: &Bus) -> Option<f64> {
        let Step::AcquirePad { origin_z, session } = self.step else {
            return None;
        };
        let (pose, current, mode) = bus.navigation()?;
        (session == current
            && matches!(mode, Mode::Takeoff | Mode::Hold)
            && pose.position_z - origin_z > 0.15)
            .then_some(pose.timestamp)
    }
    pub fn receipt(&self) -> Receipt {
        Receipt {
            mission: self.mission.clone(),
            phase: self.phase(),
        }
    }
    fn enter(&mut self, step: Step) {
        self.step = step;
        self.entered = Instant::now();
        self.sequence = nanos().max(self.sequence + 1);
        self.since = None;
        self.last_approach_sample = None;
        self.approach_height = ApproachHeight::default();
        self.yaw_since = None;
        self.lost_since = None;
        self.track_request = None;
        if !matches!(step, Step::Recover | Step::NeedsOperator) {
            self.pad_abort = None;
        }
        if matches!(step, Step::NeedsOperator) {
            self.mission
                .reason
                .get_or_insert_with(|| "operator intervention required".into());
        }
    }
    pub fn interrupt(&mut self, reason: &str) {
        if matches!(self.step, Step::NeedsOperator) {
            return;
        }
        self.mission.reason.get_or_insert_with(|| reason.to_owned());
        if self.return_requested {
            self.enter(Step::NeedsOperator);
        } else {
            self.enter(Step::Recover);
        }
    }
    pub fn cancel(&mut self) {
        self.mission
            .reason
            .get_or_insert_with(|| OPERATOR_CANCELLED.into());
        self.return_requested = true;
    }

    pub fn request_return(&mut self) -> bool {
        if matches!(
            self.step,
            Step::Hover
                | Step::RequestTrack { .. }
                | Step::Navigate
                | Step::WaypointStop
                | Step::Dwell
                | Step::Hold
                | Step::PadApproach { .. }
                | Step::PadLand { .. }
                | Step::AwaitDisarm { .. }
                | Step::Ground { .. }
        ) {
            self.return_requested = true;
            return true;
        }
        false
    }
    fn sustained(&mut self, condition: bool, stamp: f64, duration: f64) -> bool {
        if condition {
            stamp - *self.since.get_or_insert(stamp) >= duration
        } else {
            self.since = None;
            false
        }
    }
    fn passing(&self) -> bool {
        self.mission
            .plan
            .waypoints
            .get(self.mission.waypoint)
            .is_some_and(|w| w.arrival == Arrival::Pass)
    }
    fn command_stamp() -> f64 {
        nanos() as f64 / 1e9
    }
    fn navigate(&mut self, reuse: bool) {
        self.enter(Step::RequestTrack {
            last_fc_report: None,
        });
        if !reuse {
            self.goal = (self.sequence as f64 / 1e9).max(self.goal.next_up());
        }
    }
    fn begin_landing(&mut self, bus: &Bus) -> firefly_error::Result<()> {
        let command = Self::command_stamp();
        bus.landing_command(
            LandingCommand::Land {
                descent_m_s: PAD_DESCENT_M_S,
            },
            command,
        )?;
        self.enter(Step::PadLand {
            started: Instant::now(),
            command,
        });
        Ok(())
    }
    fn begin_approach(&mut self, bus: &Bus) -> firefly_error::Result<()> {
        let command = Self::command_stamp();
        bus.landing_command(
            LandingCommand::Hold {
                target: self.approach_target(),
            },
            command,
        )?;
        self.enter(Step::PadApproach {
            started: Instant::now(),
            command,
        });
        if !bus.landing_active() {
            self.goal = command.max(self.goal.next_up());
        }
        Ok(())
    }

    fn approach_target(&self) -> PadTarget {
        PadTarget {
            x: 0.,
            y: 0.,
            z: self.mission.pad_target().z,
        }
    }

    fn return_yaw_odom(&self) -> Option<f64> {
        Some(wrap(
            self.pad_yaw0? - rotation_of(self.alignment?).euler_angles().2,
        ))
    }

    fn approach_alignment(
        &mut self,
        mut alignment: PadAlignmentMessage,
        odom: OdomMessage,
        pad: OdomMessage,
        settled: bool,
    ) -> Option<(PadAlignmentMessage, f64)> {
        let measured_z = pad.position_z - odom.position_z;
        let height_error = (alignment.translation[2] - measured_z).abs();
        if height_error >= 0.2 || !height_error.is_finite() {
            self.since = None;
            return None;
        }
        let previous = self.approach_height.translation;
        let translation = self
            .approach_height
            .observe(pad.timestamp, measured_z, settled)?;
        if previous.is_some_and(|old| old != translation) {
            self.goal = Self::command_stamp().max(self.goal.next_up());
            self.since = None;
            self.last_approach_sample = None;
        }
        alignment.translation[2] = translation;
        Some((alignment, height_error))
    }

    fn approach_preview(
        &mut self,
        bus: &mut Bus,
        status: LandingStatusMessage,
        fc: FcStatusMessage,
        command: f64,
    ) -> firefly_error::Result<()> {
        let window = Duration::from_millis(150);
        let Some(departure) = self.alignment else {
            self.enter(Step::NeedsOperator);
            return Ok(());
        };
        let Some((odom, pad)) = bus.paired_pad_odometry(window) else {
            return Ok(());
        };
        if status.target_visible != 1 || status.command_timestamp != command {
            self.since = None;
            return Ok(());
        }
        let planner = bus.planner.within(window);
        let settled = fc.mode == Mode::Track.code()
            && speed(odom) <= 0.12
            && planner.is_some_and(|p| p.goal_timestamp == self.goal && p.finished == 1);
        let Some((alignment, height_error)) =
            self.approach_alignment(departure, odom, pad, settled)
        else {
            return Ok(());
        };
        let rotation = rotation_of(alignment);
        let target = self.approach_target();
        let position = rotation.inverse()
            * (Vector3::new(target.x, target.y, target.z) - Vector3::from(alignment.translation));
        let mode = Mode::from_code(fc.mode);
        if mode == Some(Mode::AttitudeFallback) {
            self.request_hold(bus)?;
        }
        if !planner.is_some_and(|p| p.goal_timestamp == self.goal) {
            let yaw = self.return_yaw_odom();
            bus.goal.publish(GoalMessage {
                timestamp: self.goal,
                position_x: position.x,
                position_y: position.y,
                position_z: position.z,
                has_yaw: u64::from(yaw.is_some()),
                yaw: yaw.unwrap_or_default(),
                arrival: STOP,
                ..Default::default()
            })?;
        }
        let odom_ref = bus
            .reference
            .within(window)
            .filter(|r| r.goal_timestamp == self.goal);
        if mode == Some(Mode::Hold) && odom_ref.is_some() {
            self.request_track(bus)?;
        }
        let continuous =
            odom_ref
                .zip(bus.pad_reference.within(window))
                .is_some_and(|(odom, pad)| {
                    pad.goal_timestamp == command && references_match(alignment, odom, pad)
                });
        if mode != Some(Mode::Track)
            || !approach_ready(&status, target)
            || !continuous
            || self
                .pad_yaw0
                .is_some_and(|yaw| wrap(status.yaw - yaw).abs() > PAD_YAW_ARRIVAL_RAD)
        {
            self.since = None;
            return Ok(());
        }
        if self
            .last_approach_sample
            .replace(pad.timestamp)
            .is_some_and(|previous| {
                !(0.0..=window.as_secs_f64()).contains(&(pad.timestamp - previous))
            })
        {
            self.since = None;
        }
        if self.sustained(speed(odom) <= 0.12, pad.timestamp, 0.5) {
            bus.lease(true)?;
            events::record_at(
                bus,
                &self.mission,
                fc.timestamp,
                json!({
                    "kind": "handover", "direction": "to_pad", "stage": "requested",
                    "command_timestamp": command,
                    "pad_sample_timestamp": pad.timestamp,
                    "odom_sample_timestamp": odom.timestamp,
                    "height_error_m": height_error,
                }),
            );
            self.since = None;
        }
        Ok(())
    }
    fn request_track(&mut self, bus: &Bus) -> firefly_error::Result<()> {
        let Some(fc) = bus.fc.fresh() else {
            return Ok(());
        };
        if self.track_request == Some(fc.sequence) || bus.pad_reference.fresh().is_none() {
            return Ok(());
        }
        let command = match Mode::from_code(fc.mode) {
            Some(Mode::ArmedGrounded | Mode::Hold) => kind::TRACK,
            Some(Mode::AttitudeFallback) => kind::HOLD,
            _ => return Ok(()),
        };
        self.sequence = nanos().max(self.sequence + 1);
        bus.command(command, 0., self.sequence)?;
        self.track_request = Some(fc.sequence);
        Ok(())
    }

    fn request_hold(&mut self, bus: &Bus) -> firefly_error::Result<()> {
        if let Some(fc) = bus.fc.fresh()
            && self.track_request != Some(fc.sequence)
        {
            self.sequence = nanos().max(self.sequence + 1);
            bus.command(kind::HOLD, 0., self.sequence)?;
            self.track_request = Some(fc.sequence);
        }
        Ok(())
    }
    /// 交接 A：把 `pad ← odom` 随第一条飞行参考交给场地固定层与规划器。
    fn handover(
        &mut self,
        bus: &mut Bus,
        readiness: Readiness,
    ) -> firefly_error::Result<&'static str> {
        let window = Duration::from_millis(150);
        let (Some(status), Some((odom, pad_odom)), Some(attitude)) = (
            bus.landing.within(window),
            bus.paired_pad_odometry(window),
            bus.attitude.within(window),
        ) else {
            return Ok("fresh_paired_pose");
        };
        if status.target_visible != 1
            || attitude.session == 0
            || (status.timestamp - pad_odom.timestamp).abs() > 0.15
        {
            return Ok("visible_synchronized_H");
        }
        let Some((observed, home)) = alignment_from_pair(&odom, &pad_odom) else {
            return Ok("finite_alignment");
        };
        let preview = bus
            .reference
            .within(window)
            .zip(bus.pad_reference.within(window));
        let shifted = self
            .alignment
            .zip(preview)
            .is_some_and(|(old, (flight, pad))| {
                flight.goal_timestamp == self.goal
                    && references_match(old, flight, pad)
                    && !references_match(observed, flight, pad)
            });
        if self.alignment.is_none() || self.mission.session != attitude.session || shifted {
            bus.alignment(observed)?;
            self.alignment = Some(observed);
            self.mission.home = home.into();
            self.mission.home_quaternion = [odom.quat_x, odom.quat_y, odom.quat_z, odom.quat_w];
            self.mission.session = attitude.session;
            self.goal = (nanos() as f64 / 1e9).max(self.goal.next_up());
        }
        if self.mission.plan.waypoints.is_empty() {
            self.enter(Step::Hover);
            return Ok("hover");
        }
        let (Some(alignment), Some(pad_ref)) = (self.alignment, bus.pad_reference.within(window))
        else {
            return Ok("pad_reference");
        };
        let target = self.mission.pad_target();
        let rotation = rotation_of(alignment);
        let position = rotation.inverse()
            * (Vector3::new(target.x, target.y, target.z) - Vector3::from(alignment.translation));
        bus.goal.publish(GoalMessage {
            timestamp: self.goal,
            position_x: position.x,
            position_y: position.y,
            position_z: position.z,
            has_yaw: 1,
            yaw: wrap(pad_ref.yaw - rotation.euler_angles().2),
            ..Default::default()
        })?;
        let Some(flight_ref) = bus.reference.within(window) else {
            return Ok("odom_reference");
        };
        if readiness != Readiness::Ready || flight_ref.goal_timestamp != self.goal {
            return Ok("preview_goal");
        }
        if !references_match(alignment, flight_ref, pad_ref) {
            return Ok("preview_continuity");
        }
        if !references_match(observed, flight_ref, pad_ref) {
            return Ok("measured_continuity");
        }
        if let Some(fc) = bus.fc.within(window).filter(|fc| {
            fc.mode == Mode::Track.code() && fc.pad_command_timestamp == pad_ref.goal_timestamp
        }) {
            bus.lease(false)?;
            events::record_at(
                bus,
                &self.mission,
                status.timestamp,
                json!({
                    "kind": "handover", "direction": "to_odom", "stage": "requested",
                    "alignment_timestamp": alignment.timestamp,
                    "translation": alignment.translation, "rotation_xyzw": alignment.rotation,
                    "pad_reference_timestamp": pad_ref.timestamp,
                    "odom_reference_timestamp": flight_ref.timestamp,
                    "goal_timestamp": self.goal,
                }),
            );
            self.enter(Step::HandoverFlight {
                after: fc.timestamp,
            });
            return Ok("released");
        }
        Ok("pad_ack")
    }

    fn record_handover_wait(&self, bus: &Bus, fc: FcStatusMessage) {
        let (pad, odom) = (bus.pad_reference.fresh(), bus.reference.fresh());
        let delta = pad
            .zip(odom)
            .zip(self.alignment)
            .map(|((p, o), mut alignment)| {
                if let Some(z) = self.approach_height.translation {
                    alignment.translation[2] = z;
                }
                let r = rotation_of(alignment);
                let pos = r * Vector3::new(o.position_x, o.position_y, o.position_z)
                    + Vector3::from(alignment.translation)
                    - Vector3::new(p.position_x, p.position_y, p.position_z);
                let vel = r * Vector3::new(o.velocity_x, o.velocity_y, o.velocity_z)
                    - Vector3::new(p.velocity_x, p.velocity_y, p.velocity_z);
                [
                    o.timestamp - p.timestamp,
                    pos.norm(),
                    vel.norm(),
                    wrap(o.yaw + r.euler_angles().2 - p.yaw),
                ]
            });
        let mut event = json!({
            "kind": "handover_wait", "reference_delta_s_m_mps_rad": delta,
            "odom_goal_matches": odom.is_some_and(|o| o.goal_timestamp == self.goal),
            "fc_pad_matches": pad.is_some_and(|p| p.goal_timestamp == fc.pad_command_timestamp),
            "pose_pair": bus.paired_pad_odometry(Duration::from_millis(150)).is_some(),
        });
        if matches!(self.step, Step::PadApproach { .. }) {
            event["pad_height_m"] = json!(bus.landing.fresh().map(|s| s.height_m));
            event["approach_translation_z"] = json!(self.approach_height.translation);
        } else {
            event["last_ready_check"] = json!(self.last_ready_check);
        }
        events::record_at(bus, &self.mission, fc.timestamp, event);
    }

    fn prearm_check(&self, bus: &Bus, fc: FcStatusMessage) -> Result<(), &'static str> {
        let preview = self
            .prearm_command
            .ok_or("down camera preview not requested")?;
        let age = Duration::from_millis(150);
        let landing = bus.landing.within(age).ok_or("landing status stale")?;
        if landing.command_timestamp != preview.command {
            return Err("landing has not acknowledged the preview command");
        }
        if !bus.down_camera_ready(fc.timestamp) {
            return Err("down camera frames stale");
        }
        let (_, session, _) = bus.navigation().ok_or("launch odometry unavailable")?;
        if Some(session) == preview.previous_session {
            return Err("waiting for restarted launch odometry");
        }
        if fc.can_arm != 1 {
            return Err("flight controller pre-arm check pending");
        }
        Ok(())
    }

    fn handshake(&mut self, bus: &Bus) -> firefly_error::Result<()> {
        use Step::{AwaitArmed, SendArm};
        if self.entered.elapsed() >= ARM_TIMEOUT {
            let reason = match bus.fc.fresh() {
                None => "flight-controller telemetry stale",
                Some(fc) => self
                    .prearm_check(bus, fc)
                    .err()
                    .unwrap_or("no armed confirmation"),
            };
            self.interrupt(&format!("arm timed out: {reason}"));
            return Ok(());
        }
        let Some(fc) = bus.fc.fresh() else {
            self.interrupt("flight-controller telemetry stale during arm");
            return Ok(());
        };
        let Some(mode) = Mode::from_code(fc.mode) else {
            self.interrupt("unknown flight-controller mode during arm");
            return Ok(());
        };
        match (self.step, mode) {
            (SendArm, Mode::Disarmed) => {
                let services: &[&str] = if self.mission.plan.waypoints.is_empty() {
                    &["firefly-rootslam"]
                } else {
                    &["firefly-rootslam", "planner", "traj"]
                };
                bus.supervisor.request(Action::Restart, services);
                let command = Self::command_stamp();
                bus.landing_command(
                    LandingCommand::Hold {
                        target: PadTarget {
                            x: 0.,
                            y: 0.,
                            z: ACQUISITION_HEIGHT_M,
                        },
                    },
                    command,
                )?;
                self.prearm_command = Some(PrearmPreview {
                    command,
                    previous_session: bus.attitude.fresh().map(|attitude| attitude.session),
                });
                self.step = AwaitArmed;
            }
            (AwaitArmed, Mode::ArmedGrounded) => {
                let Some((pose, session, _)) = bus.navigation() else {
                    self.interrupt("launch odometry lost before takeoff");
                    return Ok(());
                };
                self.launch = Some((session, pose.position_z));
                self.enter(Step::AcquirePad {
                    origin_z: pose.position_z,
                    session,
                });
            }
            (AwaitArmed, Mode::Disarmed) => {
                let ready = self.prearm_check(bus, fc).is_ok();
                if held(&mut self.lost_since, ready, Duration::from_millis(350))
                    && self.track_request != Some(fc.sequence)
                {
                    self.sequence = nanos().max(self.sequence + 1);
                    bus.command(kind::ARM, 0., self.sequence)?;
                    self.track_request = Some(fc.sequence);
                }
            }
            _ => {
                self.interrupt(&format!("unexpected FC {} during PadTakeoff", mode.name()));
            }
        }
        Ok(())
    }

    fn acquire_pad(&mut self, bus: &Bus, origin_z: f64, session: u64) -> firefly_error::Result<()> {
        let Some((pose, current, mode)) = bus.navigation() else {
            self.interrupt("lost launch odometry");
            return Ok(());
        };
        if current != session {
            self.interrupt("launch odometry session changed");
            return Ok(());
        }
        let Some(fc) = bus.fc.fresh() else {
            self.interrupt("flight-controller telemetry stale during takeoff");
            return Ok(());
        };
        let age = Duration::from_millis(250);
        let landing = bus.landing.within(age);
        let pad = bus.pad_odom.within(age);
        let altitude = pose.position_z - origin_z;
        if self.entered.elapsed() > PAD_TAKEOFF_TIMEOUT {
            self.interrupt(&format!(
                "low hover timed out: mode={}, height={altitude:.3}, odom_speed={:.3}, H_visible={:?}, pad_age={:?}, pad_speed={:?}",
                mode.name(), speed(pose), landing.map(|s| s.target_visible),
                pad.map(|p| pose.timestamp - p.timestamp), pad.map(speed)
            ));
            return Ok(());
        }
        match mode {
            Mode::ArmedGrounded => {
                if self.track_request != Some(fc.sequence) {
                    self.sequence = nanos().max(self.sequence + 1);
                    bus.command(kind::TAKEOFF, ACQUISITION_HEIGHT_M, self.sequence)?;
                    self.track_request = Some(fc.sequence);
                }
            }
            Mode::Takeoff | Mode::Hold => {
                let stable = mode == Mode::Hold
                    && (altitude - ACQUISITION_HEIGHT_M).abs() < 0.05
                    && speed(pose) < 0.15
                    && landing.is_some_and(|s| {
                        self.prearm_command
                            .is_some_and(|preview| preview.command == s.command_timestamp)
                            && s.target_visible == 1
                    })
                    && pad.is_some_and(|p| {
                        (p.timestamp - pose.timestamp).abs() <= age.as_secs_f64() && speed(p) < 0.15
                    });
                if self.sustained(stable, pad.map_or(0., |p| p.timestamp), 0.35)
                    && pad.is_some_and(|p| (pose.timestamp - p.timestamp).abs() <= 0.15)
                {
                    let command = Self::command_stamp();
                    bus.landing_command(
                        LandingCommand::Takeoff {
                            target: self.mission.pad_target(),
                        },
                        command,
                    )?;
                    self.prearm_command = None;
                    self.enter(Step::PadTakeoff {
                        started: Instant::now(),
                        command,
                    });
                }
            }
            _ => self.interrupt("FC left takeoff or low hover before Pad takeover"),
        }
        Ok(())
    }

    fn takeoff_failed(
        &mut self,
        bus: &Bus,
        status: &LandingStatusMessage,
        started: Instant,
    ) -> firefly_error::Result<bool> {
        let deviation = self
            .pad_yaw0
            .is_some_and(|yaw0| wrap(status.yaw - yaw0).abs() > PAD_YAW_LIMIT_RAD);
        let yaw_exceeded = held(&mut self.yaw_since, deviation, PAD_YAW_HOLD);
        let lost = held(
            &mut self.lost_since,
            status.target_visible == 0,
            H_LOST_HOLD,
        );
        if started.elapsed() >= PAD_TAKEOFF_TIMEOUT || yaw_exceeded || lost {
            self.begin_landing(bus)?;
            return Ok(true);
        }
        Ok(false)
    }

    #[allow(clippy::too_many_lines)]
    fn tick_pad(&mut self, bus: &mut Bus) -> firefly_error::Result<()> {
        let Some(status) = bus.landing.within(Duration::from_millis(500)) else {
            if !matches!(self.step, Step::PadApproach { started, .. } if started.elapsed() < H_LOST_PATIENCE)
            {
                self.mission.attention = Some("landing status stale during pad phase".into());
                if matches!(
                    self.step,
                    Step::PadTakeoff { .. }
                        | Step::SensingInit { .. }
                        | Step::AwaitSensing { .. }
                        | Step::SensingTimeout { .. }
                ) {
                    self.interrupt("landing status stale during pad phase");
                } else {
                    self.enter(Step::NeedsOperator);
                }
            }
            return Ok(());
        };
        let Some(fc) = bus.fc.fresh() else {
            self.interrupt("flight-controller telemetry stale during pad phase");
            return Ok(());
        };
        let Some(mode) = Mode::from_code(fc.mode) else {
            self.interrupt("unknown flight-controller mode during pad phase");
            return Ok(());
        };
        if mode == Mode::Disarmed {
            self.interrupt("FC disarmed during pad phase");
            return Ok(());
        }
        match self.step {
            Step::PadTakeoff { started, command } => {
                if self.pad_yaw0.is_none()
                    && status.command_timestamp == command
                    && status.target_visible == 1
                    && status.reference_yaw.is_finite()
                {
                    self.pad_yaw0 = Some(status.reference_yaw);
                }
                if self.takeoff_failed(bus, &status, started)? {
                    return Ok(());
                }
                if self.pad_yaw0.is_some() {
                    self.request_track(bus)?;
                }
                if mode == Mode::Track && at_pad(&status, self.mission.pad_target(), self.pad_yaw0)
                {
                    bus.supervisor.request(Action::Restart, &["depth"]);
                    bus.depth_health.reset_streak();
                    self.sensing.reset();
                    self.enter(Step::SensingInit {
                        retries: 0,
                        started: Instant::now(),
                    });
                }
            }
            Step::SensingInit { retries, started } => {
                if self.entered.elapsed() >= Duration::from_millis(200) {
                    self.enter(Step::AwaitSensing { retries, started });
                }
            }
            Step::AwaitSensing { retries, started } => {
                if held(
                    &mut self.lost_since,
                    status.target_visible == 0,
                    H_LOST_HOLD,
                ) {
                    self.begin_landing(bus)?;
                } else if started.elapsed() >= SENSING_TIMEOUT {
                    self.record_handover_wait(bus, fc);
                    events::record_at(
                        bus,
                        &self.mission,
                        fc.timestamp,
                        json!({
                            "kind": "sensing_timeout",
                            "stereo_landmarks": bus.attitude.fresh().map(|a| a.stereo_landmarks),
                            "posterior_age_s": bus.attitude.fresh().map(|a| a.timestamp - a.posterior_time),
                            "depth_ready": bus.depth_health.ready(fc.timestamp),
                            "pad_age_s": bus.pad_odom.fresh().map(|p| fc.timestamp - p.timestamp),
                            "aligned": self.alignment.is_some(),
                            "longest_vio_hold_s": self.sensing.longest_vio_hold.as_secs_f64(),
                            "stale_posterior_ticks": self.sensing.stale_posterior_ticks,
                            "sparse_stereo_ticks": self.sensing.sparse_stereo_ticks,
                            "drift_resets": self.sensing.drift_resets,
                        }),
                    );
                    self.enter(Step::SensingTimeout { retries });
                } else {
                    let readiness = self.sensing.observe(bus);
                    if readiness == Readiness::Ready
                        || (readiness == Readiness::Preparing
                            && !self.mission.plan.waypoints.is_empty())
                    {
                        let check = self.handover(bus, readiness)?;
                        if readiness == Readiness::Ready {
                            self.last_ready_check = Some((fc.timestamp, check));
                        }
                    }
                }
            }
            Step::SensingTimeout { retries }
                if self.entered.elapsed() >= Duration::from_millis(200) =>
            {
                if retries < SENSING_RETRIES {
                    if !bus.depth_health.ready(fc.timestamp) {
                        bus.supervisor.request(Action::Restart, &["depth"]);
                        bus.depth_health.reset_streak();
                    }
                    self.sensing.reset();
                    self.last_ready_check = None;
                    self.enter(Step::SensingInit {
                        retries: retries + 1,
                        started: Instant::now(),
                    });
                } else {
                    self.begin_approach(bus)?;
                }
            }
            Step::PadApproach { started, command } => {
                let lost = held(
                    &mut self.lost_since,
                    status.target_visible == 0,
                    H_LOST_PATIENCE,
                );
                if lost {
                    self.enter(Step::NeedsOperator);
                    return Ok(());
                }
                if started.elapsed() >= PAD_APPROACH_TIMEOUT {
                    self.record_handover_wait(bus, fc);
                    self.enter(Step::NeedsOperator);
                } else if !bus.landing_active() {
                    self.approach_preview(bus, status, fc, command)?;
                } else if self.sustained(
                    mode == Mode::Track
                        && fc.pad_command_timestamp == command
                        && status.command_timestamp == command
                        && approach_ready(&status, self.approach_target()),
                    status.timestamp,
                    0.5,
                ) {
                    if !self.mission.plan.waypoints.is_empty() && self.alignment.is_some() {
                        events::record_at(
                            bus,
                            &self.mission,
                            fc.timestamp,
                            json!({
                                "kind": "handover", "direction": "to_pad", "stage": "confirmed",
                                "command_timestamp": command,
                            }),
                        );
                    }
                    self.begin_landing(bus)?;
                } else {
                    self.request_track(bus)?;
                }
            }
            Step::PadLand { started, command } => {
                self.request_track(bus)?;
                if mode == Mode::Track
                    && status.touchdown == 1
                    && status.target_visible == 1
                    && status.command_timestamp == command
                    && fc.can_disarm == 1
                    && fc.pad_command_timestamp == command
                {
                    bus.command(kind::DISARM, 0., self.sequence)?;
                    self.enter(Step::AwaitDisarm { command });
                } else if mode == Mode::Track
                    && status.command_timestamp == command
                    && fc.pad_command_timestamp == command
                    && pad_phase(&status) == Some(PadPhase::Landing)
                    && status.target_visible == 1
                    && (0.08..=ACQUISITION_HEIGHT_M).contains(&status.height_m)
                    && status.lateral_x.hypot(status.lateral_y) < 0.15
                    && let Some((session, ground)) = self.launch
                    && let Some(att) = bus.attitude.within(Duration::from_millis(100))
                    && att.session == session
                    && (0.0..=0.1).contains(&(att.timestamp - att.posterior_time))
                    && let Some((odom, pad)) = bus.paired_pad_odometry(Duration::from_millis(150))
                    && (odom.position_z - ground - pad.position_z).abs() < 0.15
                {
                    self.enter(Step::FinalDescent { session });
                } else if status.target_visible == 0 && status.height_m > 0.3 {
                    if held(&mut self.lost_since, true, H_LOST_HOLD) {
                        self.enter(Step::NeedsOperator);
                    }
                } else {
                    self.lost_since = None;
                }
                if started.elapsed() >= PAD_LAND_TIMEOUT
                    && matches!(self.step, Step::PadLand { .. })
                {
                    self.enter(Step::NeedsOperator);
                }
            }
            _ => {}
        }
        Ok(())
    }

    fn final_descent(&mut self, bus: &Bus, session: u64) -> firefly_error::Result<()> {
        let Some(fc) = bus.fc.within(Duration::from_millis(250)) else {
            self.interrupt("flight-controller telemetry stale during final descent");
            return Ok(());
        };
        match Mode::from_code(fc.mode) {
            Some(Mode::Disarmed) => self.enter(Step::Ground {
                first: fc.timestamp,
                last: fc,
            }),
            _ if self.entered.elapsed() >= PAD_LAND_TIMEOUT => {
                self.interrupt("final descent timed out");
            }
            Some(Mode::Land) => {}
            Some(Mode::Track | Mode::Hold)
                if bus
                    .navigation()
                    .is_some_and(|(_, current, _)| session == current) =>
            {
                self.send_recovery_command(bus, fc.sequence, kind::LAND)?;
            }
            Some(Mode::Track | Mode::Hold) if self.entered.elapsed() < Duration::from_secs(1) => {}
            _ => self.interrupt("flight-controller feedback unavailable during final descent"),
        }
        Ok(())
    }

    fn await_disarm(&mut self, bus: &Bus, command: f64) -> firefly_error::Result<()> {
        let window = Duration::from_millis(250);
        let Some(fc) = bus.fc.within(window).filter(|fc| fc.timestamp.is_finite()) else {
            self.interrupt("flight-controller telemetry stale during disarm");
            return Ok(());
        };
        match Mode::from_code(fc.mode) {
            Some(Mode::Disarmed) => {
                self.enter(Step::Ground {
                    first: fc.timestamp,
                    last: fc,
                });
            }
            Some(Mode::Track) => {
                if fc.can_disarm == 1
                    && fc.pad_command_timestamp == command
                    && self.track_request != Some(fc.sequence)
                    && bus.landing.within(window).is_some_and(|s| {
                        s.target_visible == 1 && s.touchdown == 1 && s.command_timestamp == command
                    })
                {
                    self.sequence = nanos().max(self.sequence + 1);
                    bus.command(kind::DISARM, 0., self.sequence)?;
                    self.track_request = Some(fc.sequence);
                }
            }
            Some(Mode::Hold | Mode::AttitudeFallback) => self.request_track(bus)?,
            _ => self.interrupt("FC left armed state during disarm"),
        }
        Ok(())
    }

    /// 连续上报 DISARMED 且序号/时间连续 0.75 s 才确认完成。
    fn ground_report(&mut self, fc: FcStatusMessage) -> bool {
        if Mode::from_code(fc.mode) != Some(Mode::Disarmed) {
            self.interrupt("FC left DISARMED during Ground");
            return false;
        }
        let Step::Ground { first, last } = &mut self.step else {
            return false;
        };
        if fc.sequence != last.sequence || fc.timestamp != last.timestamp {
            let gap = fc.timestamp - last.timestamp;
            if fc.sequence != last.sequence.wrapping_add(1) || gap <= 0. || gap >= 0.75 {
                *first = fc.timestamp;
            }
            *last = fc;
            if fc.timestamp - *first >= 0.75 {
                self.enter(if self.mission.reason.is_some() {
                    Step::Interrupted
                } else {
                    Step::Complete
                });
                return true;
            }
        }
        false
    }

    fn ground(&mut self, bus: &Bus) {
        let Some(fc) = bus.fc.fresh() else {
            return;
        };
        if self.ground_report(fc) {
            bus.supervisor
                .request(Action::Stop, &["firefly-rootslam", "depth"]);
        }
    }

    fn route(&mut self, bus: &Bus, pose: OdomMessage, mode: Mode) -> firefly_error::Result<()> {
        let i = self.mission.waypoint;
        let [x, y, z] = self.mission.point(i);
        let passing = self.passing();
        let planner = bus.planner.fresh().filter(|p| {
            p.goal_timestamp == self.goal && (pose.timestamp - p.timestamp).abs() < 0.5
        });
        let reference = bus.reference.fresh().is_some_and(|r| {
            r.goal_timestamp == self.goal && (pose.timestamp - r.timestamp).abs() < 0.5
        });
        if planner.is_none() {
            self.publish_goal(bus)?;
        }
        if let Some(fc) = bus.fc.fresh()
            && self
                .step
                .request_track(mode, fc.sequence, reference && planner.is_some())
        {
            self.sequence = nanos().max(self.sequence + 1);
            bus.command(kind::TRACK, 0., self.sequence)?;
        }
        if mode == Mode::Track && passing && planner.is_some_and(|p| p.passed == 1) {
            self.mission.waypoint += 1;
            self.navigate(!self.passing());
        } else if self.sustained(
            mode == Mode::Track
                && !passing
                && planner.is_some_and(|p| p.finished == 1)
                && (pose.position_x - x)
                    .hypot(pose.position_y - y)
                    .hypot(pose.position_z - z)
                    <= 0.15
                && speed(pose) <= 0.12,
            pose.timestamp,
            0.5,
        ) {
            if i == self.mission.plan.waypoints.len() {
                self.begin_approach(bus)?;
            } else {
                self.enter(Step::WaypointStop);
            }
        }
        Ok(())
    }

    fn publish_goal(&self, bus: &Bus) -> firefly_error::Result<()> {
        let i = self.mission.waypoint;
        let [x, y, z] = self.mission.point(i);
        let previous_z = i
            .checked_sub(1)
            .map_or(self.mission.home[2] + self.mission.plan.altitude, |j| {
                self.mission.point(j)[2]
            });
        bus.goal.publish(GoalMessage {
            timestamp: self.goal,
            position_x: x,
            position_y: y,
            position_z: z,
            arrival: if self.passing() { PASS } else { STOP },
            next_position: self.mission.point(i + 1),
            max_drop_below_goal_m: z - z.min(previous_z) + firefly_mission::CRUISE_HEIGHT_MARGIN_M,
            ..Default::default()
        })?;
        Ok(())
    }

    fn send_recovery_command(
        &mut self,
        bus: &Bus,
        report: u64,
        command: u8,
    ) -> firefly_error::Result<()> {
        if self.track_request != Some(report) {
            self.sequence = nanos().max(self.sequence + 1);
            bus.command(command, 0., self.sequence)?;
            self.track_request = Some(report);
        }
        Ok(())
    }

    fn owns_pad(bus: &Bus) -> bool {
        bus.landing_active()
            || bus
                .fc
                .within(Duration::from_millis(250))
                .is_some_and(|fc| fc.pad_command_timestamp > 0. && fc.mode != Mode::Disarmed.code())
    }

    fn suspended_status(&self, bus: &Bus) -> Option<LandingStatusMessage> {
        bus.landing.within(Duration::from_millis(250)).filter(|s| {
            pad_phase(s) == Some(PadPhase::Fault) && Some(s.command_timestamp) == self.pad_abort
        })
    }

    fn suspend_pad(&mut self, bus: &Bus) -> firefly_error::Result<()> {
        let command = *self.pad_abort.get_or_insert_with(Self::command_stamp);
        if self.suspended_status(bus).is_none() {
            bus.landing_command(LandingCommand::Abort, command)?;
        }
        Ok(())
    }

    fn recover_pad(
        &mut self,
        bus: &Bus,
        fc: FcStatusMessage,
        mode: Mode,
    ) -> firefly_error::Result<()> {
        let Some(status) = self
            .suspended_status(bus)
            .filter(|s| s.target_visible == 1 && s.command_timestamp == fc.pad_command_timestamp)
        else {
            return Ok(());
        };
        if !bus
            .pad_odom
            .within(Duration::from_millis(250))
            .is_some_and(|p| p.is_initialized && (p.timestamp - status.timestamp).abs() <= 0.25)
        {
            return Ok(());
        }
        match mode {
            Mode::ArmedGrounded if fc.can_disarm == 1 => {
                self.send_recovery_command(bus, fc.sequence, kind::DISARM)
            }
            Mode::Track if status.height_m.is_finite() => self.begin_landing(bus),
            Mode::Hold | Mode::AttitudeFallback => self.request_track(bus),
            _ => Ok(()),
        }
    }

    fn recovery(&mut self, bus: &Bus) -> firefly_error::Result<()> {
        let pad = Self::owns_pad(bus);
        let fc = bus
            .fc
            .within(Duration::from_millis(250))
            .filter(|fc| fc.timestamp.is_finite());
        let mode = fc.and_then(|fc| Mode::from_code(fc.mode));
        if let Some(fc) = fc.filter(|_| mode == Some(Mode::Disarmed)) {
            self.enter(Step::Ground {
                first: fc.timestamp,
                last: fc,
            });
            return Ok(());
        }
        if matches!(self.step, Step::NeedsOperator) {
            return Ok(());
        }
        if self.entered.elapsed() >= PAD_LAND_TIMEOUT
            || (!pad && mode == Some(Mode::AttitudeFallback))
        {
            self.mission.attention = Some(format!(
                "disarm unconfirmed, FC {}",
                mode.map_or("unavailable", Mode::name)
            ));
            self.enter(Step::NeedsOperator);
            return Ok(());
        }
        let (Some(fc), Some(mode)) = (fc, mode) else {
            return Ok(());
        };
        if pad {
            return self.recover_pad(bus, fc, mode);
        }
        if self.pad_abort.is_some() {
            self.enter(Step::NeedsOperator);
            return Ok(());
        }
        match mode {
            Mode::ArmedGrounded => self.send_recovery_command(bus, fc.sequence, kind::DISARM),
            Mode::Takeoff | Mode::Hold | Mode::Track => {
                self.send_recovery_command(bus, fc.sequence, kind::LAND)
            }
            _ => Ok(()),
        }
    }

    pub fn prepare_stop(&mut self, bus: &Bus) -> ServiceStop {
        if self.pad_abort.is_some()
            || Self::owns_pad(bus)
            || self.step.is_pad()
            || matches!(self.step, Step::HandoverFlight { .. })
        {
            self.await_stop_ground();
            return ServiceStop::PadGround;
        }
        if !matches!(
            self.step,
            Step::Recover | Step::NeedsOperator | Step::Ground { .. }
        ) {
            self.interrupt("service stopping");
        }
        ServiceStop::Ordinary {
            deadline: Instant::now() + Duration::from_secs(2),
        }
    }

    pub fn await_stop_ground(&mut self) {
        self.mission
            .reason
            .get_or_insert_with(|| "service stopping".into());
        if !matches!(self.step, Step::NeedsOperator | Step::Ground { .. })
            && !self.phase().terminal()
        {
            self.enter(Step::NeedsOperator);
        }
    }

    /// Finalize an isolated simulation whose provider is being torn down.
    pub fn finish_hil(&mut self) {
        self.mission
            .reason
            .get_or_insert_with(|| "USB HIL session ended".into());
        self.enter(Step::Interrupted);
    }

    fn route_timed_out(&mut self) {
        if self.mission.waypoint < self.mission.plan.waypoints.len() {
            self.mission.reason = Some(format!("waypoint {} timed out", self.mission.waypoint));
            self.return_requested = true;
            self.mission.waypoint = self.mission.plan.waypoints.len();
            self.navigate(false);
        } else {
            self.mission
                .reason
                .get_or_insert_with(|| "return waypoint timed out".into());
            self.enter(Step::NeedsOperator);
        }
    }

    fn tick_flight(&mut self, bus: &Bus) -> firefly_error::Result<()> {
        let phase = self.phase();
        if self.return_requested
            && !matches!(self.step, Step::Hold)
            && self.mission.waypoint < self.mission.plan.waypoints.len()
        {
            self.mission.waypoint = self.mission.plan.waypoints.len();
            self.navigate(false);
        }
        if self.entered.elapsed() > self.step.timeout(self.mission.plan.hover_seconds) {
            if matches!(self.step, Step::Navigate | Step::RequestTrack { .. }) {
                self.route_timed_out();
            } else if matches!(self.step, Step::Hold) {
                if bus.navigation().is_some_and(|(_, session, mode)| {
                    session == self.mission.session && matches!(mode, Mode::Track | Mode::Hold)
                }) {
                    if self.mission.plan.waypoints.is_empty() {
                        self.begin_approach(bus)?;
                    } else {
                        self.return_requested = true;
                        self.mission.waypoint = self.mission.plan.waypoints.len();
                        self.navigate(false);
                    }
                } else {
                    self.enter(Step::NeedsOperator);
                }
            } else if self.return_requested {
                self.enter(Step::NeedsOperator);
            } else {
                self.enter(Step::Hold);
            }
            return Ok(());
        }
        let Some((pose, session, mode)) = bus.navigation() else {
            if !matches!(self.step, Step::Hold) {
                self.enter(Step::Hold);
            }
            return Ok(());
        };
        if session != self.mission.session {
            self.mission.attention = Some("VIO session changed".into());
            self.enter(Step::NeedsOperator);
            return Ok(());
        }
        if mode == Mode::AttitudeFallback {
            if !matches!(self.step, Step::Hold) {
                self.enter(Step::Hold);
            }
            self.request_hold(bus)?;
            return Ok(());
        }
        if !matches!(mode, Mode::Hold | Mode::Track) {
            self.interrupt(&format!("unexpected FC {} during {phase:?}", mode.name()));
            return Ok(());
        }
        let step = self.step;
        match step {
            Step::Hover
                if self.return_requested
                    || self.entered.elapsed().as_secs_f64() >= self.mission.plan.hover_seconds =>
            {
                self.begin_approach(bus)?;
            }
            Step::Hover => self.request_track(bus)?,
            Step::Navigate if mode == Mode::Hold || bus.heartbeat.fresh().is_none() => {
                self.enter(Step::Hold);
                if mode == Mode::Track {
                    bus.command(kind::HOLD, 0., self.sequence)?;
                }
            }
            Step::RequestTrack { .. } | Step::Navigate => self.route(bus, pose, mode)?,
            Step::Hold if self.mission.plan.waypoints.is_empty() => self.enter(Step::Hover),
            Step::Hold if bus.heartbeat.fresh().is_some() => self.navigate(true),
            Step::WaypointStop if mode == Mode::Track => {
                bus.command(kind::HOLD, 0., self.sequence)?;
            }
            Step::WaypointStop => {
                self.enter(Step::Dwell);
                self.since = bus.fc.fresh().map(|fc| fc.timestamp);
            }
            Step::Dwell
                if bus.fc.fresh().is_some_and(|fc| {
                    self.sustained(
                        mode == Mode::Hold,
                        fc.timestamp,
                        self.mission.plan.hover_seconds,
                    )
                }) =>
            {
                if self.mission.waypoint == self.mission.plan.waypoints.len() {
                    self.begin_approach(bus)?;
                } else {
                    self.mission.waypoint += 1;
                    self.navigate(false);
                }
            }
            _ => {}
        }
        Ok(())
    }

    fn confirm_handover(&mut self, bus: &Bus, after: f64) {
        let window = Duration::from_millis(150);
        if let Some(fc) = bus
            .fc
            .within(window)
            .filter(|fc| odom_handover_confirmed(*fc, after, self.goal))
            && bus
                .reference
                .within(window)
                .is_some_and(|r| r.goal_timestamp == self.goal)
        {
            events::record_at(
                bus,
                &self.mission,
                fc.timestamp,
                json!({
                    "kind": "handover", "direction": "to_odom", "stage": "confirmed",
                    "goal_timestamp": fc.tracked_odom_goal,
                }),
            );
            self.navigate(false);
        } else if self.entered.elapsed() >= Duration::from_secs(1) {
            self.enter(Step::NeedsOperator);
        }
    }

    pub fn tick(&mut self, bus: &mut Bus, _team: u32) -> firefly_error::Result<()> {
        self.tick_state(bus)?;
        if !matches!(self.step, Step::AwaitArmed | Step::AcquirePad { .. })
            && self.prearm_command.is_some()
        {
            bus.landing_command(LandingCommand::Release, Self::command_stamp())?;
            self.prearm_command = None;
        }
        if matches!(self.step, Step::Recover | Step::NeedsOperator)
            && (self.pad_abort.is_some() || Self::owns_pad(bus))
        {
            self.suspend_pad(bus)?;
        }
        Ok(())
    }

    fn tick_state(&mut self, bus: &mut Bus) -> firefly_error::Result<()> {
        bus.lease(
            self.step.is_pad()
                || (matches!(self.step, Step::FinalDescent { .. })
                    && bus.landing_active()
                    && !bus.fc.fresh().is_some_and(|fc| {
                        matches!(Mode::from_code(fc.mode), Some(Mode::Land | Mode::Disarmed))
                    }))
                || (matches!(self.step, Step::PadApproach { .. }) && bus.landing_active())
                || (matches!(
                    self.step,
                    Step::Recover | Step::NeedsOperator | Step::Ground { .. }
                ) && Self::owns_pad(bus))
                || (matches!(self.step, Step::Hold) && self.mission.plan.waypoints.is_empty()),
        )?;
        if self.mission.reason.as_deref() == Some(OPERATOR_CANCELLED) {
            match self.step {
                Step::AcquirePad { .. } => {
                    self.enter(Step::Recover);
                    return self.recovery(bus);
                }
                Step::SendArm => {
                    self.enter(Step::Interrupted);
                    return Ok(());
                }
                Step::AwaitArmed => {
                    if self.entered.elapsed() >= ARM_TIMEOUT {
                        self.enter(Step::NeedsOperator);
                        return Ok(());
                    }
                    if let Some(fc) = bus.fc.fresh() {
                        if fc.mode == Mode::ArmedGrounded.code() {
                            self.enter(Step::Recover);
                            return self.recovery(bus);
                        }
                        if fc.mode == Mode::Disarmed.code()
                            && self.track_request != Some(fc.sequence)
                        {
                            self.enter(Step::Ground {
                                first: fc.timestamp,
                                last: fc,
                            });
                        }
                    }
                    return Ok(());
                }
                Step::PadTakeoff { .. }
                | Step::SensingInit { .. }
                | Step::AwaitSensing { .. }
                | Step::SensingTimeout { .. } => {
                    return self.begin_landing(bus);
                }
                _ => {}
            }
        }
        match self.step {
            Step::SendArm | Step::AwaitArmed => self.handshake(bus),
            Step::AcquirePad { origin_z, session } => self.acquire_pad(bus, origin_z, session),
            Step::PadTakeoff { .. }
            | Step::SensingInit { .. }
            | Step::AwaitSensing { .. }
            | Step::SensingTimeout { .. }
            | Step::PadApproach { .. }
            | Step::PadLand { .. } => self.tick_pad(bus),
            Step::HandoverFlight { after } => {
                self.confirm_handover(bus, after);
                Ok(())
            }
            Step::FinalDescent { session } => self.final_descent(bus, session),
            Step::AwaitDisarm { command } => {
                if self.entered.elapsed() >= DISARM_TIMEOUT {
                    self.enter(Step::NeedsOperator);
                } else {
                    self.await_disarm(bus, command)?;
                }
                Ok(())
            }
            Step::Ground { .. } => {
                if self.entered.elapsed() >= GROUND_TIMEOUT {
                    self.interrupt("Ground timed out");
                } else {
                    self.ground(bus);
                }
                Ok(())
            }
            Step::RequestTrack { .. }
            | Step::Navigate
            | Step::Hover
            | Step::Hold
            | Step::WaypointStop
            | Step::Dwell => self.tick_flight(bus),
            Step::Recover | Step::NeedsOperator => self.recovery(bus),
            Step::Complete | Step::Interrupted => Ok(()),
        }
    }
}

#[cfg(test)]
mod contract {
    use super::{
        Flight, Mission, Mode, Phase, Receipt, ServiceStop, Step, at_pad, odom_handover_confirmed,
    };
    use firefly_mission::{Arrival, Plan};
    use firefly_pubsub::attitude::{ATTITUDE_TOPIC, AttitudeMessage};
    use firefly_pubsub::camera::{CAMERA_DOWN_TOPIC, DownImageMessage};
    use firefly_pubsub::fc_status::FcStatusMessage;
    use firefly_pubsub::landing::{LandingStatusMessage, PadPhase};
    use std::time::Instant;

    #[test]
    fn outbound_handover_requires_fresh_ack_of_checked_goal() {
        let mut fc = FcStatusMessage {
            timestamp: 2.,
            mode: Mode::Track.code(),
            ..Default::default()
        };
        assert!(!odom_handover_confirmed(fc, 1., 42.));
        fc.tracked_odom_goal = 41.;
        assert!(!odom_handover_confirmed(fc, 1., 42.));
        fc.tracked_odom_goal = 42.;
        assert!(!odom_handover_confirmed(fc, 2., 42.));
        fc.pad_command_timestamp = 10.;
        assert!(!odom_handover_confirmed(fc, 1., 42.));
        fc.pad_command_timestamp = 0.;
        assert!(odom_handover_confirmed(fc, 1., 42.));
    }

    use super::{Bus, H_LOST_HOLD, LandingCommand, OdomMessage, PAD_LAND_TIMEOUT, kind};
    use firefly_pubsub::{
        activity::{ACTIVITY_TOPIC, ActivityReceiver, LANDING},
        command::CommandMessage,
        fc_status::{FC_STATUS_BUFFER_SIZE, FC_STATUS_TOPIC},
        landing::{
            LANDING_COMMAND_TOPIC, LANDING_STATUS_TOPIC, LandingCommandMessage, PAD_ODOMETRY_TOPIC,
        },
        publish::Publisher,
        request::MissionRequest,
        subscriber::Subscriber,
    };
    use iceoryx2::prelude::{Config, NodeBuilder, ipc};

    struct PadRig {
        node: firefly_pubsub::node::IpcNode,
        bus: Bus,
        fc: Publisher<FcStatusMessage>,
        status: Publisher<LandingStatusMessage>,
        odom: Publisher<OdomMessage>,
        landing: Subscriber<LandingCommandMessage>,
        commands: Subscriber<CommandMessage>,
        activity: ActivityReceiver,
    }

    impl PadRig {
        fn new(label: &str) -> Self {
            let mut config = Config::default();
            config.global.prefix = format!("ffpad{}-{label}-", std::process::id())
                .as_str()
                .try_into()
                .unwrap();
            let node = NodeBuilder::new()
                .config(&config)
                .create::<ipc::Service>()
                .unwrap();
            Self {
                bus: Bus::open_on(&node).unwrap(),
                fc: Publisher::with_topic_buffer_publishers(
                    &node,
                    FC_STATUS_TOPIC,
                    Some(FC_STATUS_BUFFER_SIZE),
                    Some(1),
                )
                .unwrap(),
                status: Publisher::with_topic_and_buffer(&node, LANDING_STATUS_TOPIC, Some(2))
                    .unwrap(),
                odom: Publisher::with_topic(&node, PAD_ODOMETRY_TOPIC).unwrap(),
                landing: Subscriber::with_topic(&node, LANDING_COMMAND_TOPIC).unwrap(),
                commands: CommandMessage::subscriber(&node).unwrap(),
                activity: ActivityReceiver::open(&node, ACTIVITY_TOPIC).unwrap(),
                node,
            }
        }

        fn tick(&mut self, flight: &mut Flight) {
            self.bus.pump().unwrap();
            flight.tick(&mut self.bus, 0).unwrap();
        }

        fn next_pad(&self) -> LandingCommandMessage {
            *self.landing.receive().unwrap().unwrap()
        }
    }

    #[test]
    fn camera_stream_arms_without_h_and_landing_waits_for_stable_observations() {
        use firefly_pubsub::odom::ODOM_TOPIC;

        let mut rig = PadRig::new("launch");
        let odom = Publisher::with_topic_and_buffer(&rig.node, ODOM_TOPIC, Some(2)).unwrap();
        let attitude =
            Publisher::with_topic_and_buffer(&rig.node, ATTITUDE_TOPIC, Some(2)).unwrap();
        let frames = Publisher::with_topic(&rig.node, CAMERA_DOWN_TOPIC).unwrap();
        let mut flight = Flight::new(mission());
        flight.prearm_command = Some(super::PrearmPreview {
            command: 10.,
            previous_session: Some(1),
        });
        flight.step = Step::AwaitArmed;

        for (i, visible) in [false, false, true, false, true, true, true, true, true]
            .into_iter()
            .enumerate()
        {
            let t = 1. + i as f64 * 0.1;
            let pose = OdomMessage {
                timestamp: t,
                position_z: super::ACQUISITION_HEIGHT_M,
                is_initialized: true,
                ..Default::default()
            };
            let fc = FcStatusMessage {
                timestamp: t,
                mode: if i == 0 { Mode::Disarmed } else { Mode::Hold }.code(),
                can_arm: 1,
                ..Default::default()
            };
            rig.fc.publish(fc).unwrap();
            odom.publish(pose).unwrap();
            attitude
                .publish(AttitudeMessage {
                    timestamp: t,
                    posterior_time: t,
                    session: if i == 0 { 1 } else { 2 },
                    quat_xyzw: [0., 0., 0., 1.],
                    angular_velocity: [0.; 3],
                    gyro_bias: [0.; 3],
                    stereo_landmarks: 40,
                })
                .unwrap();
            rig.status
                .publish(LandingStatusMessage {
                    timestamp: t,
                    command_timestamp: 10.,
                    target_visible: u32::from(visible),
                    ..Default::default()
                })
                .unwrap();
            rig.bus.pump().unwrap();
            if i == 0 {
                assert_eq!(
                    flight.prearm_check(&rig.bus, fc),
                    Err("down camera frames stale")
                );
                frames
                    .publish(DownImageMessage {
                        timestamp: t,
                        ..Default::default()
                    })
                    .unwrap();
                rig.bus.pump().unwrap();
                assert_eq!(
                    flight.prearm_check(&rig.bus, fc),
                    Err("waiting for restarted launch odometry")
                );
                let old = rig.bus.attitude.fresh().unwrap();
                attitude
                    .publish(AttitudeMessage {
                        session: 2,
                        timestamp: t + 0.001,
                        ..old
                    })
                    .unwrap();
                rig.bus.pump().unwrap();
                assert!(flight.prearm_check(&rig.bus, fc).is_ok());
                flight.enter(Step::AcquirePad {
                    origin_z: 0.,
                    session: 2,
                });
                continue;
            }
            if visible {
                rig.odom.publish(pose).unwrap();
            }
            rig.tick(&mut flight);
            assert!(!rig.bus.landing_active());
            if i < 8 {
                assert!(matches!(flight.step, Step::AcquirePad { .. }));
            }
        }
        assert!(matches!(flight.step, Step::PadTakeoff { .. }));
        assert!(matches!(
            LandingCommand::decode(&rig.next_pad()),
            Some(LandingCommand::Takeoff { .. })
        ));
    }

    #[test]
    fn pad_recovery_and_service_stop_use_pad_without_vio() {
        let mut rig = PadRig::new("resume");
        let mut flight = Flight::new(mission());
        flight.enter(Step::PadTakeoff {
            started: Instant::now(),
            command: 1.,
        });
        rig.status
            .publish(LandingStatusMessage {
                timestamp: 1.,
                ..Default::default()
            })
            .unwrap();
        rig.tick(&mut flight);
        let abort = rig.next_pad();
        assert!(matches!(
            LandingCommand::decode(&abort),
            Some(LandingCommand::Abort)
        ));
        assert!(rig.bus.landing_active());
        assert_eq!(flight.phase(), Phase::Recover);
        assert!(rig.commands.receive().unwrap().is_none());

        rig.status
            .publish(LandingStatusMessage {
                timestamp: 2.,
                phase: PadPhase::Fault.code(),
                command_timestamp: abort.timestamp,
                target_visible: 1,
                height_m: 0.9,
                ..Default::default()
            })
            .unwrap();
        rig.fc
            .publish(FcStatusMessage {
                timestamp: 2.,
                sequence: 5,
                mode: Mode::Track.code(),
                pad_command_timestamp: abort.timestamp,
                ..Default::default()
            })
            .unwrap();
        rig.tick(&mut flight);
        assert_eq!(flight.phase(), Phase::Recover);
        assert!(rig.landing.receive().unwrap().is_none());
        rig.odom
            .publish(OdomMessage {
                timestamp: 2.,
                is_initialized: true,
                ..Default::default()
            })
            .unwrap();
        rig.tick(&mut flight);
        assert_eq!(flight.phase(), Phase::PadLand);
        let land = rig.next_pad();
        assert!(matches!(
            LandingCommand::decode(&land),
            Some(LandingCommand::Land { .. })
        ));
        assert!(rig.commands.receive().unwrap().is_none());

        let stopping = flight.prepare_stop(&rig.bus);
        rig.tick(&mut flight);
        assert!(!stopping.complete(&flight, &rig.bus));
        assert_eq!(flight.phase(), Phase::NeedsOperator);
        let stop = rig.next_pad();
        assert!(matches!(
            LandingCommand::decode(&stop),
            Some(LandingCommand::Abort)
        ));
        assert!(stop.timestamp > land.timestamp && rig.bus.landing_active());
        rig.status
            .publish(LandingStatusMessage {
                timestamp: 3.,
                phase: PadPhase::Fault.code(),
                command_timestamp: stop.timestamp,
                target_visible: 1,
                ..Default::default()
            })
            .unwrap();
        rig.tick(&mut flight);
        assert!(!stopping.complete(&flight, &rig.bus));
        assert_eq!(flight.phase(), Phase::NeedsOperator);
        assert!(rig.landing.receive().unwrap().is_none());
    }

    #[test]
    fn pad_service_stop_renews_real_lease_until_disarm_is_confirmed() {
        use std::time::Duration;
        let mut rig = PadRig::new("stop");
        let mut flight = Flight::new(mission());
        let (supervisor, sensor_requests) = crate::supervisor::Supervisor::test_channel();
        rig.bus.supervisor = supervisor;
        flight.enter(Step::PadLand {
            started: Instant::now(),
            command: 1.,
        });
        rig.bus.lease(true).unwrap();
        assert!(rig.activity.poll(LANDING).unwrap());
        let stopping = flight.prepare_stop(&rig.bus);
        assert!(stopping == ServiceStop::PadGround);
        rig.tick(&mut flight);
        let abort = rig.next_pad();
        assert!(matches!(
            LandingCommand::decode(&abort),
            Some(LandingCommand::Abort)
        ));

        let started = Instant::now();
        let mut sequence = 1;
        while started.elapsed() <= Duration::from_millis(1200) {
            let timestamp = 2. + started.elapsed().as_secs_f64();
            rig.fc
                .publish(FcStatusMessage {
                    timestamp,
                    sequence,
                    mode: Mode::Track.code(),
                    pad_command_timestamp: abort.timestamp,
                    ..Default::default()
                })
                .unwrap();
            rig.status
                .publish(LandingStatusMessage {
                    timestamp,
                    phase: PadPhase::Fault.code(),
                    command_timestamp: abort.timestamp,
                    target_visible: 1,
                    height_m: 0.9,
                    ..Default::default()
                })
                .unwrap();
            rig.odom
                .publish(OdomMessage {
                    timestamp,
                    is_initialized: true,
                    ..Default::default()
                })
                .unwrap();
            rig.tick(&mut flight);
            assert!(rig.bus.navigation().is_none());
            assert!(flight.suspended_status(&rig.bus).is_some());
            assert!(!stopping.complete(&flight, &rig.bus));
            assert!(rig.activity.poll(LANDING).unwrap());
            assert!(rig.commands.receive().unwrap().is_none());
            assert!(sensor_requests.try_recv().is_err());
            sequence += 1;
            std::thread::sleep(Duration::from_millis(20));
        }

        for i in 0_u32..=8 {
            rig.fc
                .publish(FcStatusMessage {
                    timestamp: 4. + f64::from(i) / 10.,
                    sequence: sequence + u64::from(i),
                    mode: Mode::Disarmed.code(),
                    ..Default::default()
                })
                .unwrap();
            rig.tick(&mut flight);
            assert_eq!(stopping.complete(&flight, &rig.bus), i == 8);
            assert!(rig.activity.poll(LANDING).unwrap());
        }
        assert_eq!(flight.phase(), Phase::Interrupted);
        assert!(matches!(
            sensor_requests.try_recv(),
            Ok((super::Action::Stop, _))
        ));
        rig.bus.lease(false).unwrap();
        assert!(!rig.activity.poll(LANDING).unwrap());
        assert!(matches!(
            LandingCommand::decode(&rig.next_pad()),
            Some(LandingCommand::Release)
        ));
    }

    #[test]
    fn final_descent_commands_land_before_releasing_pad_feedback() {
        use firefly_pubsub::{
            attitude::{ATTITUDE_TOPIC, AttitudeMessage},
            odom::ODOM_TOPIC,
        };
        let mut rig = PadRig::new("final");
        let odom = Publisher::with_topic_and_buffer(&rig.node, ODOM_TOPIC, Some(2)).unwrap();
        let attitude =
            Publisher::with_topic_and_buffer(&rig.node, ATTITUDE_TOPIC, Some(2)).unwrap();
        let mut flight = Flight::new(mission());
        flight.launch = Some((7, 1.));
        flight.enter(Step::PadLand {
            started: Instant::now(),
            command: 2.,
        });
        for (t, height, command) in [
            (3., 0.6, 2.),
            (3.1, 0.38, 2.),
            (3.2, 0.38, 2.),
            (3.3, 0.38, 0.),
        ] {
            let pose = OdomMessage {
                timestamp: t,
                is_initialized: true,
                position_z: 1. + height,
                quat_w: 1.,
                ..Default::default()
            };
            odom.publish(pose).unwrap();
            attitude
                .publish(AttitudeMessage {
                    timestamp: t,
                    posterior_time: t - 0.04,
                    session: 7,
                    quat_xyzw: [0., 0., 0., 1.],
                    angular_velocity: [0.; 3],
                    gyro_bias: [0.; 3],
                    stereo_landmarks: 45,
                })
                .unwrap();
            rig.odom
                .publish(OdomMessage {
                    position_z: 0.38,
                    ..pose
                })
                .unwrap();
            rig.status
                .publish(LandingStatusMessage {
                    timestamp: t,
                    phase: PadPhase::Landing.code(),
                    height_m: 0.38,
                    command_timestamp: 2.,
                    target_visible: 1,
                    ..Default::default()
                })
                .unwrap();
            rig.fc
                .publish(FcStatusMessage {
                    timestamp: t,
                    sequence: (t * 100.).round() as u64,
                    mode: if command == 0. {
                        Mode::Land
                    } else {
                        Mode::Track
                    }
                    .code(),
                    pad_command_timestamp: command,
                    ..Default::default()
                })
                .unwrap();
            rig.tick(&mut flight);
            if height > 0.5 {
                assert!(matches!(flight.step, Step::PadLand { .. }));
            } else {
                assert!(matches!(flight.step, Step::FinalDescent { .. }));
            }
            let request = rig.commands.receive().unwrap();
            assert_eq!(
                request.as_ref().map(|c| c.kind),
                (t == 3.2).then_some(kind::LAND)
            );
        }
    }

    #[test]
    fn pad_land_exits_issue_abort_for_h_loss_and_timeout() {
        let mut rig = PadRig::new("loss");
        let mut flight = Flight::new(mission());
        for (i, (elapsed, h_lost)) in [(std::time::Duration::ZERO, true), (PAD_LAND_TIMEOUT, false)]
            .into_iter()
            .enumerate()
        {
            let time = 5. + f64::from(u32::try_from(i).unwrap());
            flight.enter(Step::PadLand {
                started: Instant::now().checked_sub(elapsed).unwrap(),
                command: 2.,
            });
            if h_lost {
                flight.lost_since = Instant::now().checked_sub(H_LOST_HOLD);
            }
            rig.fc
                .publish(FcStatusMessage {
                    timestamp: time,
                    mode: Mode::Track.code(),
                    pad_command_timestamp: 2.,
                    ..Default::default()
                })
                .unwrap();
            rig.status
                .publish(LandingStatusMessage {
                    timestamp: time,
                    phase: PadPhase::Landing.code(),
                    command_timestamp: 2.,
                    target_visible: u32::from(!h_lost),
                    height_m: 0.9,
                    ..Default::default()
                })
                .unwrap();
            rig.tick(&mut flight);
            assert_eq!(flight.phase(), Phase::NeedsOperator);
            assert!(matches!(
                LandingCommand::decode(&rig.next_pad()),
                Some(LandingCommand::Abort)
            ));
            assert!(rig.bus.landing_active());
            assert!(rig.commands.receive().unwrap().is_none());
        }
    }

    #[test]
    fn ordinary_recovery_retries_once_per_new_fc_report() {
        let mut rig = PadRig::new("retry");
        let mut flight = Flight::new(mission());
        flight.enter(Step::Recover);
        let mut previous = 0;
        for (timestamp, sequence) in [(4., 6), (4.1, 7)] {
            rig.fc
                .publish(FcStatusMessage {
                    timestamp,
                    sequence,
                    mode: Mode::Track.code(),
                    ..Default::default()
                })
                .unwrap();
            rig.tick(&mut flight);
            let request = rig.commands.receive().unwrap().unwrap();
            assert_eq!(request.kind, kind::LAND);
            assert!(request.sequence > previous);
            previous = request.sequence;
            rig.tick(&mut flight);
            assert!(rig.commands.receive().unwrap().is_none());
        }
    }

    fn plan() -> Plan {
        Plan {
            altitude: 1.,
            hover_seconds: 2.,
            return_offset: [0., 0.],
            pad_hold: [0.1, -0.2, 1.],
            precision_land: true,
            waypoints: Vec::new(),
        }
    }

    fn receipt(phase: Phase) -> Receipt {
        let value = serde_json::json!({
            "id":"survey","run":"boot","phase":phase,"session":7,"flight_number":null,
            "home":[0.,0.,0.],"home_quaternion":[0.,0.,0.,1.],"waypoint":0,
            "plan":plan_value(),
            "reason":null,"attention":null
        });
        serde_json::from_value(value).unwrap()
    }

    fn plan_value() -> serde_json::Value {
        serde_json::json!({
            "altitude":1.,"hover_seconds":2.,"return_offset":[0.,0.],
            "pad_hold":[0.1,-0.2,1.],"precision_land":true,"waypoints":[]
        })
    }

    fn mission() -> Mission {
        Mission {
            id: "survey".into(),
            run: "boot".into(),
            plan: plan(),
            home: [0.; 3],
            home_quaternion: [0., 0., 0., 1.],
            session: 7,
            waypoint: 0,
            flight_number: None,
            reason: None,
            attention: None,
        }
    }

    #[test]
    fn waypoint_deadline_starts_return_and_return_has_a_deadline() {
        let mut mission = mission();
        mission.plan.waypoints.push(firefly_mission::Waypoint {
            offset: [4., 0., 1.7],
            arrival: Arrival::Pass,
        });
        let mut flight = Flight::new(mission);
        let rig = PadRig::new("waypoint-timeout");
        flight.enter(Step::Navigate);
        flight.entered -= std::time::Duration::from_secs(101);
        flight.tick_flight(&rig.bus).unwrap();
        assert_eq!(flight.phase(), Phase::Return);
        assert_eq!(
            flight.mission.reason.as_deref(),
            Some("waypoint 0 timed out")
        );
        flight.entered -= std::time::Duration::from_secs(101);
        flight.tick_flight(&rig.bus).unwrap();
        assert_eq!(flight.phase(), Phase::NeedsOperator);
    }

    #[test]
    fn return_height_changes_only_after_distinct_settled_measurements() {
        let mut height = super::ApproachHeight::default();
        assert_eq!(height.observe(0., -0.1, false), None);
        for i in 0..8 {
            let t = 1. + f64::from(i) * 0.1;
            let z = if i < 3 { 0.22 } else { 0.13 };
            assert_eq!(height.observe(t, z, false), None);
            assert_eq!(height.observe(t, z, false), None);
        }
        assert_eq!(height.observe(1.8, 0.1, false), Some(0.13));
        for i in 0..18 {
            let t = 2. + f64::from(i) * 0.1;
            assert_eq!(height.observe(t, 0.22, i >= 10), Some(0.13));
        }
        assert_eq!(height.observe(3.8, 0.22, true), Some(0.22));
    }

    #[test]
    fn return_handover_uses_the_planned_pad_height_over_the_marker() {
        let mut mission = mission();
        mission.plan.pad_hold = [0.1, -0.2, 1.9];
        let target = Flight::new(mission).approach_target();
        assert_eq!([target.x, target.y, target.z], [0., 0., 1.9]);
        let mut observation = LandingStatusMessage {
            phase: PadPhase::Holding.code(),
            height_m: 1.9,
            target_visible: 1,
            ..Default::default()
        };
        assert!(super::approach_ready(&observation, target));
        observation.height_m = 1.2;
        assert!(!super::approach_ready(&observation, target));
    }

    #[test]
    fn return_lease_requires_half_a_second_of_paired_camera_samples() {
        use firefly_pubsub::{
            landing::{PAD_REFERENCE_TOPIC, PadAlignmentMessage},
            odom::ODOM_TOPIC,
            reference::{REFERENCE_TOPIC, ReferenceMessage},
        };
        let mut rig = PadRig::new("return-lease");
        let odom = Publisher::with_topic_and_buffer(&rig.node, ODOM_TOPIC, Some(2)).unwrap();
        let route = Publisher::with_topic_and_buffer(&rig.node, REFERENCE_TOPIC, Some(2)).unwrap();
        let pad = Publisher::with_topic(&rig.node, PAD_REFERENCE_TOPIC).unwrap();
        let mut flight = Flight::new(mission());
        flight.mission.plan.pad_hold = [0., 0., 1.9];
        flight.goal = 2.;
        flight.alignment = Some(PadAlignmentMessage {
            timestamp: 1.,
            translation: [0.; 3],
            rotation: [0., 0., 0., 1.],
        });
        for stamp in (2..10)
            .map(|i| f64::from(i) / 10.)
            .chain([1., 1., 1.1, 1.2, 1.5, 1.6, 1.7, 1.8, 1.9, 2.])
        {
            let pose = OdomMessage {
                timestamp: stamp,
                position_z: 1.9,
                is_initialized: true,
                quat_w: 1.,
                ..Default::default()
            };
            let route_height = 1.81;
            odom.publish(OdomMessage {
                position_z: route_height,
                ..pose
            })
            .unwrap();
            rig.odom.publish(pose).unwrap();
            let reference = ReferenceMessage {
                timestamp: stamp,
                position_z: route_height,
                goal_timestamp: flight.goal,
                ..Default::default()
            };
            route.publish(reference).unwrap();
            pad.publish(ReferenceMessage {
                goal_timestamp: 3.,
                position_z: pose.position_z,
                ..reference
            })
            .unwrap();
            rig.bus.pump().unwrap();
            let status = LandingStatusMessage {
                timestamp: stamp,
                phase: PadPhase::Holding.code(),
                height_m: 1.9,
                lateral_x: 0.177,
                target_visible: 1,
                command_timestamp: 3.,
                ..Default::default()
            };
            let fc = FcStatusMessage {
                timestamp: stamp,
                mode: Mode::Track.code(),
                ..Default::default()
            };
            flight
                .approach_preview(&mut rig.bus, status, fc, 3.)
                .unwrap();
            assert_eq!(rig.bus.landing_active(), stamp == 2.);
        }
    }

    #[test]
    fn track_retries_on_fresh_hold_reports_until_acknowledged() {
        let mut step = Step::RequestTrack {
            last_fc_report: None,
        };
        assert!(!step.request_track(Mode::Hold, 7, false));
        assert!(step.request_track(Mode::Hold, 7, true));
        assert!(!step.request_track(Mode::Hold, 7, true));
        assert!(step.request_track(Mode::Hold, 8, true));
        assert!(!step.request_track(Mode::Track, 9, true));
        assert!(!step.request_track(Mode::Hold, 10, true));
    }

    #[test]
    fn receipt_roundtrip_includes_the_pad_hold_point() {
        let receipt = receipt(Phase::Arm);
        let encoded = serde_json::to_value(&receipt).unwrap();
        assert_eq!(
            encoded["plan"]["pad_hold"],
            serde_json::json!([0.1, -0.2, 1.])
        );
        let decoded: Receipt = serde_json::from_value(encoded).unwrap();
        assert_eq!(decoded.mission.plan, plan());
    }

    #[test]
    fn pad_arrival_checks_wrapped_heading_against_latched_yaw() {
        let target = mission().pad_target();
        let mut status = LandingStatusMessage {
            height_m: target.z,
            target_visible: 1,
            phase: PadPhase::Holding.code(),
            yaw: (-179_f64).to_radians(),
            ..Default::default()
        };
        let yaw0 = Some(179_f64.to_radians());
        assert!(at_pad(&status, target, yaw0));
        assert!(!at_pad(&status, target, None));
        status.yaw = (-177_f64).to_radians();
        assert!(!at_pad(&status, target, yaw0));
    }

    #[test]
    fn pad_steps_keep_their_own_receipts() {
        let steps = [
            (
                Step::PadTakeoff {
                    started: Instant::now(),
                    command: 1.,
                },
                Phase::PadTakeoff,
            ),
            (
                Step::SensingInit {
                    retries: 0,
                    started: Instant::now(),
                },
                Phase::SensingInit,
            ),
            (Step::SensingTimeout { retries: 1 }, Phase::SensingTimeout),
            (
                Step::PadApproach {
                    started: Instant::now(),
                    command: 1.,
                },
                Phase::PadApproach,
            ),
            (
                Step::PadLand {
                    started: Instant::now(),
                    command: 1.,
                },
                Phase::PadLand,
            ),
        ];
        for (step, phase) in steps {
            assert_eq!(step.phase(), phase);
        }
    }

    #[test]
    fn ground_requires_contiguous_disarmed_reports() {
        let mut flight = Flight::new(mission());
        flight.enter(Step::Ground {
            first: 1.,
            last: FcStatusMessage {
                sequence: 10,
                timestamp: 1.,
                mode: Mode::Disarmed.code(),
                ..Default::default()
            },
        });
        let report = |sequence, timestamp| FcStatusMessage {
            sequence,
            timestamp,
            mode: Mode::Disarmed.code(),
            ..Default::default()
        };
        for (seq, stamp) in [(10, 1.), (11, 1.1), (11, 1.1), (15, 1.5), (16, 2.5)] {
            flight.ground_report(report(seq, stamp));
            assert_eq!(flight.phase(), Phase::Ground);
        }
        for i in 1_u32..=8 {
            let complete =
                flight.ground_report(report(16 + u64::from(i), 2.5 + f64::from(i) / 10.));
            assert_eq!(
                flight.phase(),
                if i < 8 {
                    Phase::Ground
                } else {
                    Phase::Complete
                }
            );
            assert_eq!(complete, i == 8);
        }
    }

    #[test]
    fn restart_recovers_in_flight_and_preserves_operator_control() {
        assert_eq!(
            Flight::resume(receipt(Phase::PadLand)).phase(),
            Phase::Recover
        );
        assert_eq!(
            Flight::resume(receipt(Phase::NeedsOperator)).phase(),
            Phase::NeedsOperator
        );
    }

    #[test]
    fn durable_receipts_and_recording_names_are_stable() {
        let phases = [
            Phase::Arm,
            Phase::Takeoff,
            Phase::Hover,
            Phase::Navigate,
            Phase::Hold,
            Phase::Dwell,
            Phase::Acquire,
            Phase::Land,
            Phase::Ground,
            Phase::Recover,
            Phase::NeedsOperator,
            Phase::Complete,
            Phase::Interrupted,
            Phase::PadTakeoff,
            Phase::SensingInit,
            Phase::SensingTimeout,
            Phase::PadApproach,
            Phase::PadLand,
        ];
        assert_eq!(
            serde_json::to_value(phases).unwrap(),
            serde_json::json!([
                "arm",
                "takeoff",
                "hover",
                "navigate",
                "hold",
                "dwell",
                "acquire",
                "land",
                "ground",
                "recover",
                "needs_operator",
                "complete",
                "interrupted",
                "pad_takeoff",
                "sensing_init",
                "sensing_timeout",
                "pad_approach",
                "pad_land"
            ])
        );
    }

    #[test]
    fn mission_offsets_are_applied_in_the_odom_home_frame() {
        let mut mission = mission();
        mission.plan.waypoints.push(firefly_mission::Waypoint {
            offset: [2., -1., 1.5],
            arrival: Arrival::Pass,
        });
        mission.home = [3., 4., 5.];
        assert_eq!(mission.point(0), [5., 3., 6.5]);
        assert_eq!(mission.point(1), [3., 4., 6.]);
    }
}
