//! Coordinate bounded position/yaw commands and a stopping tail on one time axis.
use firefly_map::{GridMap, SegmentRule};
use firefly_trajectory::{Endpoint, Minco, MincoBuilder, SolverOrder, Trajectory};
use nalgebra::{DMatrix, DVector, Point3, Vector3};
use std::time::Duration;

use crate::{Planner, PlannerConfig};

/// EGO-derived angular envelope, in rad/s and rad/s².
pub const MAX_YAW_RATE: f64 = 2. * std::f64::consts::PI;
pub const MAX_YAW_ACCELERATION: f64 = 5. * std::f64::consts::PI;

#[derive(Clone)]
pub struct MotionContext {
    /// Coverage diagnostics only; execution uses the same optimistic policy as EGO search.
    pub measured_at: f64,
    pub evidence_max_age: Duration,
    pub measured_yaw: f64,
    /// Half of the calibrated horizontal field of view, in radians.
    pub view_half_angle: f64,
}

pub(crate) struct Motion {
    pub position: Trajectory,
    pub yaw: Trajectory,
    pub reaches_goal: bool,
}

pub(crate) fn unwrap_near(previous: f64, angle: f64) -> f64 {
    previous + (angle - previous + std::f64::consts::PI).rem_euclid(2. * std::f64::consts::PI)
        - std::f64::consts::PI
}

fn endpoint(position: Vector3<f64>) -> Endpoint {
    Endpoint {
        position,
        velocity: Vector3::zeros(),
        acceleration: Vector3::zeros(),
    }
}

fn segment(start: Endpoint, end: Endpoint, duration: f64) -> Option<Trajectory> {
    Minco::single_piece(start, end, duration).ok()
}

/// Exact prefix: cutting a polynomial changes its duration, not its coefficients.
pub(crate) fn prefix(trajectory: &Trajectory, duration: f64) -> Option<Trajectory> {
    if !duration.is_finite() || duration <= 0. || duration > trajectory.duration() + 1e-9 {
        return None;
    }
    let mut left = duration;
    let mut times = Vec::new();
    for &time in trajectory.durations().iter() {
        times.push(time.min(left));
        left -= time;
        if left <= 1e-9 {
            break;
        }
    }
    Trajectory::from_coefficients(
        trajectory
            .coefficients()
            .rows(0, times.len() * 6)
            .into_owned(),
        DVector::from_vec(times),
    )
    .ok()
}

fn append(first: &Trajectory, second: &Trajectory) -> Option<Trajectory> {
    let rows = first.coefficients().nrows();
    let coefficients = DMatrix::from_fn(rows + second.coefficients().nrows(), 3, |r, c| {
        if r < rows {
            first.coefficients()[(r, c)]
        } else {
            second.coefficients()[(r - rows, c)]
        }
    });
    Trajectory::from_coefficients(
        coefficients,
        DVector::from_iterator(
            first.pieces() + second.pieces(),
            first
                .durations()
                .iter()
                .chain(second.durations().iter())
                .copied(),
        ),
    )
    .ok()
}

/// Check every voxel crossed by chords between trajectory samples at up to 10 ms intervals.
/// Unknown space remains traversable, matching the position optimizer and EGO map queries.
pub(crate) fn executable(
    map: &GridMap,
    trajectory: &Trajectory,
    from: f64,
    config: &PlannerConfig,
) -> bool {
    let dt = (map.resolution() / (2. * config.max_velocity)).min(0.01);
    let duration = trajectory.duration();
    if !dt.is_finite()
        || dt <= 0.
        || !from.is_finite()
        || duration < 0.
        || !duration.is_finite()
        || duration / dt > 20_000.
    {
        return false;
    }
    let start_t = from.max(0.);
    let count = ((duration - start_t).max(0.) / dt).ceil() as usize;
    let durations = trajectory.durations().as_slice();
    let last_piece = durations.len() - 1;
    let mut piece = 0usize;
    let mut piece_start = 0.0_f64;
    let init_t = start_t.min(duration);
    while piece < last_piece && init_t >= piece_start + durations[piece] {
        piece_start += durations[piece];
        piece += 1;
    }
    let mut previous = trajectory.eval_piece_position(piece, init_t - piece_start);
    let v_lim2 = (config.max_velocity + 1e-6).powi(2);
    let a_lim2 = (config.max_acceleration + 1e-6).powi(2);
    let j_lim2 = (config.max_jerk + 1e-6).powi(2);
    for i in 0..=count {
        let t = (start_t + i as f64 * dt).min(duration);
        while piece < last_piece && t >= piece_start + durations[piece] {
            piece_start += durations[piece];
            piece += 1;
        }
        let (p, vel, acc, jerk) = trajectory.eval_piece_pvaj(piece, t - piece_start);
        if !p.x.is_finite()
            || !p.y.is_finite()
            || !p.z.is_finite()
            || !vel.x.is_finite()
            || !vel.y.is_finite()
            || !vel.z.is_finite()
            || !acc.x.is_finite()
            || !acc.y.is_finite()
            || !acc.z.is_finite()
            || vel.norm_squared() > v_lim2
            || acc.norm_squared() > a_lim2
            || jerk.norm_squared() > j_lim2
            || !map.segment_is_clear(
                std::mem::replace(&mut previous, p),
                p,
                SegmentRule::KnownObstacles,
            )
        {
            return false;
        }
    }
    true
}

fn angular_feasible(yaw: &Trajectory) -> bool {
    let duration = yaw.duration();
    let n = (duration / 0.01).ceil() as usize;
    if n > 20_000 {
        return false;
    }
    let durations = yaw.durations().as_slice();
    let last_piece = durations.len() - 1;
    let coeffs = yaw.coefficients().as_slice();
    let mut piece = 0usize;
    let mut piece_start = 0.0_f64;
    let max_rate = MAX_YAW_RATE + 1e-6;
    let max_acc = MAX_YAW_ACCELERATION + 1e-6;
    for i in 0..=n {
        let t = (i as f64 * 0.01).min(duration);
        while piece < last_piece && t >= piece_start + durations[piece] {
            piece_start += durations[piece];
            piece += 1;
        }
        let tl = t - piece_start;
        let c = &coeffs[piece * 6..piece * 6 + 6];
        let pos = c[0] + tl * (c[1] + tl * (c[2] + tl * (c[3] + tl * (c[4] + tl * c[5]))));
        let vel =
            c[1] + tl * (2.0 * c[2] + tl * (3.0 * c[3] + tl * (4.0 * c[4] + tl * 5.0 * c[5])));
        let acc = 2.0 * c[2] + tl * (6.0 * c[3] + tl * (12.0 * c[4] + tl * 20.0 * c[5]));
        if !pos.is_finite() || vel.abs() > max_rate || acc.abs() > max_acc {
            return false;
        }
    }
    true
}

pub(crate) fn yaw_trajectory(
    position: &Trajectory,
    initial: Vector3<f64>,
    goal: Option<f64>,
) -> Option<Trajectory> {
    let desired = goal.unwrap_or_else(|| {
        let direction = look_direction(position, 0., 1.);
        if direction.xy().norm() > 0.1 {
            direction.y.atan2(direction.x)
        } else {
            initial.x
        }
    });
    let angle = unwrap_near(initial.x, desired);
    let start = Endpoint {
        position: Vector3::new(initial.x, 0., 0.),
        velocity: Vector3::new(initial.y, 0., 0.),
        acceleration: Vector3::new(initial.z, 0., 0.),
    };
    let end = endpoint(Vector3::new(angle, 0., 0.));
    let curve = segment(start, end, position.duration())?;
    if position.pieces() == 1 {
        return Some(curve);
    }
    // Express the same yaw quintic in local time on each position segment.
    let mut coefficients = DMatrix::zeros(6 * position.pieces(), 3);
    let mut time = 0.;
    for (piece, duration) in position.durations().iter().enumerate() {
        let sample = curve.eval_piece(0, time);
        let terms = [
            sample.position.x,
            sample.velocity.x,
            sample.acceleration.x / 2.,
            sample.jerk.x / 6.,
            sample.snap.x / 24.,
            curve.coefficients()[(5, 0)],
        ];
        coefficients
            .column_mut(0)
            .rows_mut(6 * piece, 6)
            .copy_from_slice(&terms);
        time += duration;
    }
    Trajectory::from_coefficients(coefficients, position.durations().clone()).ok()
}

fn brake(start: Endpoint, duration: f64) -> Option<Trajectory> {
    let end = start.position
        + start.velocity * (duration / 2.)
        + start.acceleration * (duration * duration / 12.);
    segment(start, endpoint(end), duration)
}

pub(crate) fn stopping_motion(
    start: Endpoint,
    map: &GridMap,
    initial_yaw: Vector3<f64>,
    config: &PlannerConfig,
) -> Option<Motion> {
    for i in 0..8 {
        let position = brake(start, 0.25 * 1.5_f64.powi(i))?;
        let yaw = yaw_trajectory(&position, initial_yaw, Some(initial_yaw.x))?;
        if executable(map, &position, 0., config) && angular_feasible(&yaw) {
            return Some(Motion {
                position,
                yaw,
                reaches_goal: false,
            });
        }
    }
    None
}

/// Commit a bounded prefix and complete stopping tail checked against known obstacles.
#[allow(clippy::too_many_arguments)]
pub(crate) fn coordinate(
    proposed: Trajectory,
    map: &GridMap,
    context: &MotionContext,
    initial_yaw: Vector3<f64>,
    goal_yaw: Option<f64>,
    config: &PlannerConfig,
    horizon_seconds: f64,
    reaches_goal: bool,
) -> Option<Motion> {
    let timed = retime(proposed, config)?;
    let proposed = &timed;
    let state = proposed.eval(0.);
    let start = Endpoint {
        position: state.position,
        velocity: state.velocity,
        acceleration: state.acceleration,
    };
    let direction = proposed.eval(proposed.duration()).position - start.position;
    // For a terminal correction within one map cell, track the requested heading
    // through the correction. Its millimetre-scale travel bearing is unstable.
    let horizontal = direction.xy().norm();
    let desired =
        if let Some(yaw) = goal_yaw.filter(|_| reaches_goal && horizontal <= map.resolution()) {
            yaw
        } else if horizontal > 1e-3 {
            direction.y.atan2(direction.x)
        } else {
            goal_yaw.unwrap_or(initial_yaw.x)
        };
    let turn = (unwrap_near(context.measured_yaw, desired) - context.measured_yaw).abs()
        > context.view_half_angle;
    log_proposal(
        proposed,
        map,
        context,
        config,
        horizon_seconds,
        desired,
        turn,
    );
    let heading_only = direction.norm() < 1e-6;
    if turn || (heading_only && goal_yaw.is_some()) {
        for i in 0..8 {
            let duration = 0.25 * 1.5_f64.powi(i);
            let stop = brake(start, duration)?;
            let end = endpoint(stop.eval(stop.duration()).position);
            let angle = unwrap_near(initial_yaw.x, desired);
            let turn_duration = (2. * (angle - initial_yaw.x).abs() / MAX_YAW_RATE)
                .max((6. * (angle - initial_yaw.x).abs() / MAX_YAW_ACCELERATION).sqrt())
                .max(0.5);
            let position = append(&stop, &segment(end, end, turn_duration)?)?;
            let yaw = yaw_trajectory(&position, initial_yaw, Some(angle))?;
            if executable(map, &position, 0., config) && angular_feasible(&yaw) {
                return Some(Motion {
                    position,
                    yaw,
                    reaches_goal: reaches_goal && heading_only,
                });
            }
        }
        return None;
    }
    if reaches_goal
        && proposed.eval(proposed.duration()).velocity.norm() < 1e-6
        && proposed.duration() <= horizon_seconds
        && executable(map, proposed, 0., config)
    {
        let yaw = yaw_trajectory(proposed, initial_yaw, goal_yaw)?;
        if angular_feasible(&yaw) {
            return Some(Motion {
                position: timed,
                yaw,
                reaches_goal: true,
            });
        }
    }
    // Bound retries and memory independently of the length of the global mission.
    let max_prefix = proposed.duration().min(horizon_seconds);
    let heading = if proposed.eval(proposed.duration()).velocity.norm_squared() > 1e-12 {
        goal_yaw.unwrap_or(desired)
    } else {
        desired
    };
    for cut in (1..=12).rev() {
        let duration = max_prefix * f64::from(cut) / 12.;
        let head = prefix(proposed, duration)?;
        if !executable(map, &head, 0., config) {
            continue;
        }
        let end = head.eval(duration);
        let start = Endpoint {
            position: end.position,
            velocity: end.velocity,
            acceleration: end.acceleration,
        };
        for i in 0..8 {
            let tail = brake(start, 0.25 * 1.5_f64.powi(i))?;
            if !executable(map, &tail, 0., config) {
                continue;
            }
            let position = append(&head, &tail)?;
            let yaw = yaw_trajectory(&position, initial_yaw, Some(heading))?;
            if angular_feasible(&yaw) {
                return Some(Motion {
                    position,
                    yaw,
                    reaches_goal: false,
                });
            }
        }
    }
    None
}

fn log_proposal(
    proposed: &Trajectory,
    map: &GridMap,
    context: &MotionContext,
    config: &PlannerConfig,
    horizon_seconds: f64,
    desired: f64,
    turn: bool,
) {
    if log::log_enabled!(target: "planner-motion", log::Level::Debug) {
        let mut previous = proposed.eval(0.).position;
        let blocked = (0..=200).find_map(|i| {
            let t = proposed.duration().min(horizon_seconds) * f64::from(i) / 200.;
            let sample = proposed.eval(t);
            let p = sample.position;
            let start = std::mem::replace(&mut previous, p);
            let reason = if map.index_of(p).is_none() {
                "window"
            } else if !map.segment_is_clear(start, p, SegmentRule::KnownObstacles) {
                "occupied"
            } else if sample.velocity.norm() > config.max_velocity + 1e-6 {
                "velocity"
            } else if sample.acceleration.norm() > config.max_acceleration + 1e-6 {
                "acceleration"
            } else if sample.jerk.norm() > config.max_jerk + 1e-6 {
                "jerk"
            } else {
                return None;
            };
            Some((t, p, reason))
        });
        let mut previous = proposed.eval(0.).position;
        let first_unobserved = (0..=200).find_map(|i| {
            let t = proposed.duration().min(horizon_seconds) * f64::from(i) / 200.;
            let p = proposed.eval(t).position;
            (!map.segment_is_clear(
                std::mem::replace(&mut previous, p),
                p,
                SegmentRule::RecentlyFree {
                    measured_at: context.measured_at,
                    max_age: context.evidence_max_age,
                },
            ))
            .then(|| {
                (
                    t,
                    p,
                    map.cell_at(p, context.measured_at, context.evidence_max_age),
                )
            })
        });
        log::debug!(target: "planner-motion", "proposal start={:?} yaw={} desired={} turn={turn} first_block={blocked:?} first_unobserved={first_unobserved:?}", proposed.eval(0.).position, context.measured_yaw, desired);
    }
}

/// Orient the camera along the spatial lookahead beyond short braking transients.
fn look_direction(trajectory: &Trajectory, from: f64, distance: f64) -> Vector3<f64> {
    let origin = trajectory.eval(from).position;
    let remaining = trajectory.duration() - from;
    let mut direction = Vector3::zeros();
    for i in 1..=100 {
        let t = from + remaining * f64::from(i) / 100.;
        direction = trajectory.eval(t).position - origin;
        if direction.xy().norm() >= distance {
            break;
        }
    }
    direction
}

/// Soft optimization penalties may exceed the envelope slightly. Refit shared
/// MINCO knots with longer times while preserving boundary PVA, then collision-check
/// the resulting curve.
fn retime(mut trajectory: Trajectory, config: &PlannerConfig) -> Option<Trajectory> {
    if !trajectory.duration().is_finite()
        || trajectory.duration() <= 0.
        || trajectory.coefficients().iter().any(|x| !x.is_finite())
    {
        return None;
    }
    let first = trajectory.eval(0.);
    let last = trajectory.eval(trajectory.duration());
    let start = Endpoint {
        position: first.position,
        velocity: first.velocity,
        acceleration: first.acceleration,
    };
    let end = Endpoint {
        position: last.position,
        velocity: last.velocity,
        acceleration: last.acceleration,
    };
    let waypoints: Vec<_> = trajectory
        .durations()
        .as_slice()
        .iter()
        .enumerate()
        .take(trajectory.pieces() - 1)
        .map(|(i, &dur)| Point3::from(trajectory.eval_piece_position(i, dur)))
        .collect();
    let mut minco: Option<Minco> = None;
    let mut times = Vec::with_capacity(trajectory.pieces());
    for _ in 0..8 {
        if !trajectory.duration().is_finite()
            || trajectory.coefficients().iter().any(|x| !x.is_finite())
        {
            return None;
        }
        let factor = (Planner::trajectory_max_vel(&trajectory) / config.max_velocity)
            .max((Planner::trajectory_max_acc(&trajectory) / config.max_acceleration).sqrt())
            .max((Planner::trajectory_max_jerk(&trajectory) / config.max_jerk).cbrt());
        if !factor.is_finite() {
            return None;
        }
        if factor <= 1. + 1e-9 {
            return Some(trajectory);
        }
        let scale = factor.max(1.01);
        times.clear();
        times.extend(trajectory.durations().as_slice().iter().map(|&d| d * scale));
        if let Some(m) = &mut minco {
            m.update(start, end, &waypoints, &times).ok()?;
            m.solve_into(&mut trajectory).ok()?;
        } else {
            let m = MincoBuilder::new(SolverOrder::MinimumJerk, start, end)
                .build(&waypoints, &times)
                .ok()?;
            m.solve_into(&mut trajectory).ok()?;
            minco = Some(m);
        }
    }
    None
}

#[cfg(test)]
mod tests {
    use super::*;
    use firefly_map::GridMapBuilder;

    fn scene(free_x: f64) -> (GridMap, MotionContext) {
        let mut map = GridMapBuilder::new(0.1, [100, 20, 20])
            .with_obstacles_inflation(0.)
            .build()
            .unwrap();
        let free = (0..100).filter(|&x| x as f64 * 0.1 < free_x).flat_map(|x| {
            (0..20).flat_map(move |y| {
                (0..20).map(move |z| ([x, y, z], firefly_map::Evidence::Free(0.)))
            })
        });
        let bounds = firefly_map::VoxelBox::centered([50, 10, 10], [100, 20, 20]).unwrap();
        map.set_online_snapshot(
            firefly_map::CollisionSnapshot::from_runs([0; 3], [100, 20, 20], []),
            firefly_map::ObservedSpace::from_voxels(0.1, bounds, free).unwrap(),
        );
        let context = MotionContext {
            measured_at: 0.,
            evidence_max_age: Duration::from_secs(1),
            measured_yaw: 0.,
            view_half_angle: 0.6,
        };
        (map, context)
    }

    fn proposal() -> Trajectory {
        segment(
            endpoint(Vector3::new(0.5, 1., 1.)),
            endpoint(Vector3::new(6.5, 1., 1.)),
            10.,
        )
        .unwrap()
    }

    #[test]
    fn passage_crosses_with_velocity_and_ends_with_a_checked_stop() {
        let (map, context) = scene(10.);
        let mut pass = endpoint(Vector3::new(2., 1., 1.));
        pass.velocity = Vector3::new(0.6, 0., 0.);
        let proposed = segment(endpoint(Vector3::new(1., 1., 1.)), pass, 2.).unwrap();
        let config = PlannerConfig::default();
        let motion = coordinate(
            proposed,
            &map,
            &context,
            Vector3::zeros(),
            None,
            &config,
            5.,
            true,
        )
        .unwrap();
        let cross = motion.position.eval(2.);
        let stop = motion.position.eval(motion.position.duration());
        assert!((cross.position - pass.position).norm() < 1e-5);
        assert!((cross.velocity - pass.velocity).norm() < 1e-5);
        assert!(stop.position.x > pass.position.x && stop.velocity.norm() < 1e-5);
        assert!(executable(&map, &motion.position, 0., &config));
    }

    #[test]
    fn unobserved_air_uses_the_same_obstacle_policy_as_position_planning() {
        let (mut map, context) = scene(0.);
        let config = PlannerConfig::default();
        let target = Vector3::new(1.5, 1., 1.1);
        let proposed =
            segment(endpoint(Vector3::new(0.5, 1., 0.989)), endpoint(target), 4.).unwrap();
        let motion = coordinate(
            proposed,
            &map,
            &context,
            Vector3::zeros(),
            None,
            &config,
            5.,
            true,
        )
        .expect("unobserved air is traversable under EGO's optimistic policy");
        assert!(motion.reaches_goal);
        assert!((motion.position.eval(motion.position.duration()).position - target).norm() < 1e-9);
        // Unknown may be traversed, but a measured obstacle must still block the curve.
        map.set_state(
            map.index_of(motion.position.eval(2.).position).unwrap(),
            firefly_map::VoxelState::Occupied,
        );
        map.inflate_obstacles();
        assert!(!executable(&map, &motion.position, 0., &config));
    }

    #[test]
    fn obstacle_boundary_requires_a_complete_stop_before_it() {
        let (mut map, context) = scene(1.4);
        for x in 14..100 {
            for y in 0..20 {
                for z in 0..20 {
                    map.set_state([x, y, z], firefly_map::VoxelState::Occupied);
                }
            }
        }
        map.inflate_obstacles();
        let config = PlannerConfig::default();
        let proposed = proposal();
        assert!(!executable(&map, &proposed, 0., &config));
        let motion = coordinate(
            proposed,
            &map,
            &context,
            Vector3::zeros(),
            None,
            &config,
            2.,
            false,
        )
        .unwrap();
        assert!(!motion.reaches_goal);
        assert!(motion.position.eval(motion.position.duration()).position.x > 0.6);
        for i in 0..=1000 {
            let state = motion
                .position
                .eval(motion.position.duration() * f64::from(i) / 1000.);
            assert!(state.position.x < 1.4);
            assert!(state.velocity.norm() <= config.max_velocity + 1e-6);
            assert!(state.acceleration.norm() <= config.max_acceleration + 1e-6);
            assert!(state.jerk.norm() <= config.max_jerk + 1e-6);
        }
        let end = motion.position.eval(motion.position.duration());
        assert!(end.velocity.norm() < 1e-9 && end.acceleration.norm() < 1e-9);
        let join = motion.position.durations()[0];
        let before = motion.position.eval(join - 1e-8);
        let after = motion.position.eval(join + 1e-8);
        assert!((before.velocity - after.velocity).norm() < 1e-6);
        assert!((before.acceleration - after.acceleration).norm() < 1e-6);
    }

    #[test]
    fn large_turn_keeps_position_and_wraps_heading_continuously() {
        let (map, mut context) = scene(10.);
        context.measured_yaw = std::f64::consts::PI;
        let initial = Vector3::new(context.measured_yaw, 0., 0.);
        let motion = coordinate(
            proposal(),
            &map,
            &context,
            initial,
            None,
            &PlannerConfig::default(),
            2.,
            false,
        )
        .unwrap();
        assert!(!motion.reaches_goal);
        assert!(angular_feasible(&motion.yaw));
        for i in 0..=100 {
            let t = motion.position.duration() * f64::from(i) / 100.;
            assert!(
                (motion.position.eval(t).position - proposal().eval(0.).position).norm() < 1e-9
            );
        }
        let yaw = motion.yaw.eval(motion.yaw.duration());
        assert!(unwrap_near(0., yaw.position.x).abs() < 1e-9);
        assert!(yaw.velocity.norm() < 1e-9);
        assert!(
            (unwrap_near(179_f64.to_radians(), -179_f64.to_radians()) - 181_f64.to_radians()).abs()
                < 1e-12
        );
    }

    #[test]
    fn emergency_brake_preserves_measured_velocity_and_acceleration() {
        let (map, _) = scene(10.);
        let start = Endpoint {
            position: Vector3::new(1., 1., 1.),
            velocity: Vector3::new(1., 0., 0.),
            acceleration: Vector3::new(0.2, 0., 0.),
        };
        let motion =
            stopping_motion(start, &map, Vector3::zeros(), &PlannerConfig::default()).unwrap();
        let first = motion.position.eval(0.);
        assert!((first.velocity - start.velocity).norm() < 1e-9);
        assert!((first.acceleration - start.acceleration).norm() < 1e-9);
        let end = motion.position.eval(motion.position.duration());
        assert!(end.position.x > start.position.x);
        assert!(end.velocity.norm() < 1e-9 && end.acceleration.norm() < 1e-9);
    }

    #[test]
    fn stationary_goal_accepts_explicit_heading_without_translation() {
        let (map, context) = scene(0.);
        let pose = endpoint(Vector3::new(0.5, 1., 1.));
        let position = segment(pose, pose, 2.).unwrap();
        let motion = coordinate(
            position,
            &map,
            &context,
            Vector3::zeros(),
            Some(1.5),
            &PlannerConfig::default(),
            2.,
            true,
        )
        .unwrap();
        assert!(motion.reaches_goal);
        assert!((motion.yaw.eval(motion.yaw.duration()).position.x - 1.5).abs() < 1e-9);
        assert!(
            (motion.position.eval(motion.position.duration()).position - pose.position).norm()
                < 1e-9
        );
    }

    #[test]
    fn retiming_preserves_moving_boundary_and_enforces_extrema() {
        let start = Endpoint {
            position: Vector3::new(1., 1., 1.),
            velocity: Vector3::new(0.5, 0., 0.),
            acceleration: Vector3::new(0.1, 0., 0.),
        };
        let end = endpoint(Vector3::new(3., 1., 1.));
        let original = segment(start, end, 1.).unwrap();
        let config = PlannerConfig::default();
        let original_duration = original.duration();
        let timed = retime(original, &config).unwrap();
        assert!(timed.duration() > original_duration);
        let first = timed.eval(0.);
        assert!((first.velocity - start.velocity).norm() < 1e-9);
        assert!((first.acceleration - start.acceleration).norm() < 1e-9);
        let last = timed.eval(timed.duration());
        assert!((last.position - end.position).norm() < 1e-9);
        for i in 0..=2000 {
            let s = timed.eval(timed.duration() * f64::from(i) / 2000.);
            assert!(s.velocity.norm() <= config.max_velocity + 1e-6);
            assert!(s.acceleration.norm() <= config.max_acceleration + 1e-6);
            assert!(s.jerk.norm() <= config.max_jerk + 1e-6);
        }
    }

    #[test]
    fn yaw_replan_keeps_turning_through_position_piece_boundaries() {
        let pose = endpoint(Vector3::new(1., 1., 1.));
        let position = append(
            &segment(pose, pose, 0.25).unwrap(),
            &segment(pose, pose, 1.75).unwrap(),
        )
        .unwrap();
        let yaw = yaw_trajectory(&position, Vector3::new(0., 1., 0.), Some(1.5)).unwrap();
        assert_eq!(yaw.durations(), position.durations());
        for i in 0..=200 {
            let t = f64::from(i) * 0.01;
            // Independent quintic with yaw(0)=0, rate(0)=1, yaw(2)=1.5,
            // zero endpoint accelerations and zero final rate.
            let expected = t + 0.375 * t.powi(3) - 0.40625 * t.powi(4) + 0.09375 * t.powi(5);
            let sample = yaw.eval(t);
            let rate = 1. + 1.125 * t.powi(2) - 1.625 * t.powi(3) + 0.46875 * t.powi(4);
            let acceleration = 2.25 * t - 4.875 * t.powi(2) + 1.875 * t.powi(3);
            assert!((sample.position.x - expected).abs() < 1e-9);
            assert!((sample.velocity.x - rate).abs() < 1e-9);
            assert!((sample.acceleration.x - acceleration).abs() < 1e-9);
        }
    }

    #[test]
    fn nearby_position_goal_is_not_mistaken_for_heading_only() {
        let (map, context) = scene(10.);
        let target = Vector3::new(0.95, 1., 1.);
        let position = segment(endpoint(Vector3::new(1., 1., 1.)), endpoint(target), 2.).unwrap();
        let motion = coordinate(
            position,
            &map,
            &context,
            Vector3::zeros(),
            Some(0.5),
            &PlannerConfig::default(),
            2.,
            true,
        )
        .unwrap();
        assert!(motion.reaches_goal);
        assert!((motion.position.eval(motion.position.duration()).position - target).norm() < 1e-9);
        assert!((motion.yaw.eval(motion.yaw.duration()).position.x - 0.5).abs() < 1e-9);
    }
}
