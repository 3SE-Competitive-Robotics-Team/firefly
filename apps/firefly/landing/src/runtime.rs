use crate::{
    RUNNING, Result,
    config::Config,
    model,
    pad::{PadController, PadFix},
    tracking,
};
use firefly_landing::geometry::HOutline;
use firefly_pubsub::{
    activity::{ACTIVITY_TOPIC, ActivityReceiver, LANDING},
    attitude::{
        ATTITUDE_TOPIC, AttitudeMessage, FC_ATTITUDE_BUFFER_SIZE, FC_ATTITUDE_TOPIC,
        FcAttitudeMessage,
    },
    camera::{CAMERA_DOWN_TOPIC, DOWN_HEIGHT, DOWN_SENSOR_ID, DOWN_WIDTH, DownImageMessage},
    fc_status::{FC_STATUS_BUFFER_SIZE, FC_STATUS_TOPIC, FcStatusMessage},
    landing::{
        LANDING_COMMAND_TOPIC, LANDING_STATUS_TOPIC, LANDING_TARGET_TOPIC, LandingCommand,
        LandingCommandMessage, LandingStatusMessage, LandingTargetMessage, PAD_ODOMETRY_TOPIC,
        PAD_REFERENCE_TOPIC, PadPhase,
    },
    node::create_node,
    odom::OdomMessage,
    publish::Publisher,
    reference::ReferenceMessage,
    subscriber::{Subscriber, SubscriberOptions},
    viz::{ScalarMessage, VizPublisher},
};
use iceoryx2_bb_posix::signal::{FetchableSignal, SignalGuard, SignalHandler};
use nalgebra::{Quaternion, UnitQuaternion};
use std::{
    collections::VecDeque,
    sync::atomic::Ordering,
    time::{Duration, Instant},
};

/// 工作资源只在 Active 中存在；Dormant 保留控制与姿态订阅。
enum Pipeline {
    Dormant,
    Active(Box<Worker>),
}

struct Worker {
    model: model::Model,
    camera: Subscriber<DownImageMessage>,
    odometry: firefly_odometry::OdometryReceiver,
    tracker: tracking::Tracker,
    last_frame: f64,
    next_inference: Instant,
}

impl Worker {
    fn start(
        config: &Config,
        node: &firefly_pubsub::node::IpcNode,
        not_before: f64,
        environment: &model::Environment,
    ) -> Result<Self> {
        Ok(Self {
            model: model::Model::load(&config.manifest(), environment)?,
            camera: Subscriber::with_topic(node, CAMERA_DOWN_TOPIC)?,
            odometry: firefly_odometry::OdometryReceiver::start()?,
            tracker: tracking::Tracker::new(config.tracking()),
            last_frame: not_before,
            next_inference: Instant::now(),
        })
    }

    /// 处理一帧并发布目标；返回本次发布的消息供 pad 控制使用。
    fn tick(
        &mut self,
        config: &Config,
        team: u32,
        session: u64,
        session_start: f64,
        targets: &Publisher<LandingTargetMessage>,
        viz: Option<&VizPublisher>,
    ) -> Result<Option<(f64, Option<HOutline>)>> {
        if Instant::now() < self.next_inference {
            return Ok(None);
        }
        let mut latest = None;
        while let Some(sample) = self.camera.receive()? {
            latest = Some(sample);
        }
        let Some(sample) = latest else {
            return Ok(None);
        };
        if sample.sensor_id != DOWN_SENSOR_ID
            || sample.width as usize != DOWN_WIDTH
            || sample.height as usize != DOWN_HEIGHT
            || !sample.timestamp.is_finite()
        {
            return Err(crate::invalid("invalid down camera message"));
        }
        if sample.timestamp <= self.last_frame || (session != 0 && sample.timestamp < session_start)
        {
            return Ok(None);
        }
        self.last_frame = sample.timestamp;
        let started = Instant::now();
        let detections = self.model.detect(&sample.data, config.confidence)?;
        let deadline = Instant::now() + Duration::from_millis(150);
        let pose = loop {
            if session == 0 || !RUNNING.load(Ordering::Relaxed) {
                break None;
            }
            let Some(bracket) = self.odometry.history().read(|history| {
                firefly_odometry::PoseBracket::find(history, sample.timestamp, 0.05)
            })?
            else {
                break None;
            };
            if let Some(pose) = bracket.and_then(|pair| pair.pose()) {
                break Some(pose);
            }
            if Instant::now() >= deadline {
                break None;
            }
            std::thread::sleep(Duration::from_millis(2));
        };
        let (target, outline) = self.tracker.process(tracking::Observation {
            session,
            team,
            timestamp: sample.timestamp,
            image: &sample.data,
            detections: &detections,
            pose,
        });
        targets.publish(target)?;
        if let Some(viz) = viz {
            let mut row = ScalarMessage::base(sample.timestamp, "landing/vision");
            row.scalar_count = 4;
            row.scalars = [
                detections.len() as f64,
                f64::from(target.valid),
                target.reprojection_px,
                started.elapsed().as_secs_f64() * 1000.,
            ];
            viz.publish(row)?;
        }
        // Schedule start-to-start, without a catch-up burst after a slow inference.
        self.next_inference =
            (started + Duration::from_secs_f64(1. / config.rate_hz)).max(Instant::now());
        Ok(Some((sample.timestamp, outline)))
    }
}

fn attitude_rotation(xyzw: [f64; 4]) -> Option<UnitQuaternion<f64>> {
    if !xyzw.iter().all(|v| v.is_finite()) {
        return None;
    }
    let q = Quaternion::new(xyzw[3], xyzw[0], xyzw[1], xyzw[2]);
    if q.norm_squared() < 1e-6 {
        return None;
    }
    Some(UnitQuaternion::new_normalize(q))
}

/// 用拍摄时刻的重力方向约束 H 所在平面。
fn pad_fix(
    settings: &tracking::Settings,
    timestamp: f64,
    outline: HOutline,
    rotation: UnitQuaternion<f64>,
) -> Option<PadFix> {
    let camera = nalgebra::Isometry3::from_parts(nalgebra::Translation3::identity(), rotation)
        * settings.camera_in_body;
    let plane = settings.geometry.horizontal_outline(&outline, &camera)?;
    Some(PadFix {
        timestamp,
        position: -plane.center - nalgebra::Vector3::z() * settings.contact_offset_m,
        yaw: rotation.euler_angles().2,
        visible: true,
    })
}

#[allow(clippy::too_many_lines)]
pub(crate) fn run(config: &Config, team: u32) -> Result<()> {
    let _guard: SignalGuard = SignalHandler::register_multiple_signals(
        &vec![FetchableSignal::Interrupt, FetchableSignal::Terminate],
        &|_| {
            RUNNING.store(false, Ordering::Relaxed);
        },
    )
    .map_err(|e| crate::external("landing.signal.register", e))?;
    let node = create_node()?;
    let log_ipc = firefly_observability::init_ipc(&node, "landing");
    let mut activity = ActivityReceiver::open(&node, ACTIVITY_TOPIC)?;
    let targets = Publisher::<LandingTargetMessage>::with_topic(&node, LANDING_TARGET_TOPIC)?;
    let attitude = Subscriber::<AttitudeMessage>::with_topic(&node, ATTITUDE_TOPIC)?;
    let fc_attitude = Subscriber::<FcAttitudeMessage>::with_options(
        &node,
        FC_ATTITUDE_TOPIC,
        SubscriberOptions {
            buffer_size: FC_ATTITUDE_BUFFER_SIZE,
            service_max_buffer_size: Some(FC_ATTITUDE_BUFFER_SIZE),
            max_publishers: Some(1),
        },
    )?;
    let commands = Subscriber::<LandingCommandMessage>::with_topic(&node, LANDING_COMMAND_TOPIC)?;
    let fc_status = Subscriber::<FcStatusMessage>::with_options(
        &node,
        FC_STATUS_TOPIC,
        SubscriberOptions {
            buffer_size: FC_STATUS_BUFFER_SIZE,
            service_max_buffer_size: Some(FC_STATUS_BUFFER_SIZE),
            max_publishers: Some(1),
        },
    )?;
    let pad_odometry = Publisher::<OdomMessage>::with_topic(&node, PAD_ODOMETRY_TOPIC)?;
    let references = Publisher::<ReferenceMessage>::with_topic(&node, PAD_REFERENCE_TOPIC)?;
    let statuses = Publisher::<LandingStatusMessage>::with_topic(&node, LANDING_STATUS_TOPIC)?;
    let status = VizPublisher::new(&node)?;
    let mut pipeline = Pipeline::Dormant;
    let mut environment = None;
    let (mut session, mut session_start, mut stamp) = (0, f64::INFINITY, 0.);
    let (mut inferences, mut next_status) = (0_u64, Instant::now());
    let mut pad = PadController::default();
    let mut command_stamp = f64::NEG_INFINITY;
    let mut fc_yaw = None;
    let mut attitude_history = VecDeque::new();
    let mut last_fc = None;
    let mut pad_active = false;
    let settings = config.tracking();
    let mut last_target = None;
    let mut last_target_at: Option<Instant> = None;
    let mut pad_tick = Instant::now();
    let mut status_tick = Instant::now();
    let mut had_lease = false;
    while RUNNING.load(Ordering::Relaxed) {
        while let Some(sample) = fc_status.receive()? {
            if last_fc
                .is_none_or(|(old, _): (FcStatusMessage, Instant)| sample.timestamp > old.timestamp)
            {
                last_fc = Some((*sample, Instant::now()));
            }
        }
        while let Some(sample) = fc_attitude.receive()? {
            if sample.timestamp.is_finite()
                && sample.timestamp == sample.posterior_time
                && fc_yaw.is_none_or(|(stamp, _, _)| sample.timestamp > stamp)
                && let Some(rotation) = attitude_rotation(sample.quat_xyzw)
            {
                fc_yaw = Some((sample.timestamp, rotation.euler_angles().2, Instant::now()));
                attitude_history.push_back((sample.timestamp, rotation));
                while attitude_history
                    .front()
                    .is_some_and(|(t, _)| sample.timestamp - t > 0.5)
                {
                    attitude_history.pop_front();
                }
            }
        }
        let yaw = fc_yaw
            .filter(|(_, _, received)| received.elapsed() < Duration::from_millis(200))
            .map(|(_, yaw, _)| yaw);
        while let Some(sample) = attitude.receive()? {
            stamp = sample.timestamp;
            if sample.session != session && sample.session != 0 {
                session = sample.session;
                session_start = sample.timestamp;
                if let Pipeline::Active(worker) = &mut pipeline {
                    worker.odometry = firefly_odometry::OdometryReceiver::start()?;
                }
                last_target = None;
                last_target_at = None;
            }
        }
        while let Some(sample) = commands.receive()? {
            if sample.timestamp <= command_stamp {
                continue;
            }
            let Some(command) = LandingCommand::decode(&sample) else {
                log::warn!("unknown landing command kind {}", sample.kind);
                continue;
            };
            if matches!(command, LandingCommand::Takeoff { .. }) {
                pad = PadController::default();
            }
            pad_active = !matches!(command, LandingCommand::Release);
            pad.command(command, yaw.unwrap_or(f64::NAN));
            command_stamp = sample.timestamp;
            pad_tick = Instant::now();
        }
        let requested = activity.poll(LANDING)?;
        if had_lease && !requested && pad_active {
            pad.command(LandingCommand::Abort, yaw.unwrap_or(f64::NAN));
        }
        if !had_lease && let Some(yaw) = yaw {
            pad.align_preview_heading(yaw);
        }
        had_lease = requested;
        let measuring = requested || pad_active;
        match (&pipeline, measuring) {
            (Pipeline::Dormant, true) => {
                log::info!("landing pipeline starting: backend={:?}", config.backend);
                if environment.is_none() {
                    environment = Some(
                        model::environment(config.backend, config.runtime.as_deref()).inspect_err(
                            |error| {
                                log::error!("landing runtime activation failed: {error}");
                                firefly_observability::pump_log_ipc(&log_ipc);
                            },
                        )?,
                    );
                }
                let worker = Worker::start(
                    config,
                    &node,
                    stamp,
                    environment.as_ref().expect("runtime initialized"),
                )
                .inspect_err(|error| {
                    log::error!("landing pipeline activation failed: {error}");
                    firefly_observability::pump_log_ipc(&log_ipc);
                })?;
                pipeline = Pipeline::Active(Box::new(worker));
                log::info!("landing pipeline active");
                next_status = Instant::now();
                // Native model compilation may outlive a lease; recheck demand before the first inference.
                continue;
            }
            (Pipeline::Active(_), false) => {
                pipeline = Pipeline::Dormant;
                last_target = None;
                last_target_at = None;
                pad = PadController::default();
                targets.publish(LandingTargetMessage {
                    timestamp: stamp,
                    session,
                    team,
                    ..Default::default()
                })?;
                log::info!(
                    "landing pipeline dormant: camera subscription, odometry worker and inference session released"
                );
                next_status = Instant::now();
            }
            _ => {}
        }
        if let (Pipeline::Active(worker), true) = (&mut pipeline, measuring)
            && let Some(target) = worker.tick(
                config,
                team,
                session,
                session_start,
                &targets,
                config.diagnostics.then_some(&status),
            )?
        {
            last_target = Some(target);
            last_target_at = Some(Instant::now());
            inferences += 1;
        }
        let status_stamp = fc_yaw.map_or(stamp, |(t, _, _)| t);
        if pad_active {
            let target_fresh =
                last_target_at.is_some_and(|at| at.elapsed() < Duration::from_millis(300));
            let fix =
                last_target
                    .filter(|_| target_fresh)
                    .zip(yaw)
                    .and_then(|((stamp, outline), _)| {
                        let (sample_time, rotation) = attitude_history
                            .iter()
                            .min_by(|a, b| (a.0 - stamp).abs().total_cmp(&(b.0 - stamp).abs()))?;
                        ((sample_time - stamp).abs() <= 0.025)
                            .then(|| pad_fix(&settings, stamp, outline?, *rotation))
                            .flatten()
                    });
            let dt = pad_tick.elapsed().as_secs_f64();
            pad_tick = Instant::now();
            let ground_gate = last_fc.is_some_and(|(fc, at)| {
                at.elapsed() <= Duration::from_millis(200)
                    && fc.pad_command_timestamp == command_stamp
                    && fc.can_disarm == 1
            });
            let mut step = pad.step(fix, dt, ground_gate);
            if step.has_pose && (step.phase != PadPhase::Idle || step.touchdown) {
                if step.visible {
                    pad_odometry.publish(step.odom(step.measured_at))?;
                }
                if let Some((sample_time, _, _)) = fc_yaw.filter(|_| yaw.is_some()) {
                    let mut reference = step.reference(sample_time);
                    reference.goal_timestamp = command_stamp;
                    references.publish(reference)?;
                }
            }
            step.actual_yaw = yaw.unwrap_or(f64::NAN);
            if status_tick.elapsed() >= Duration::from_millis(50) {
                // H 断流时仍沿用飞控采样时钟上报可见性。
                statuses.publish(step.status(status_stamp, command_stamp))?;
                status_tick = Instant::now();
            }
        }
        if status_stamp.is_finite() && Instant::now() >= next_status {
            let mut row = ScalarMessage::base(status_stamp, "landing/runtime");
            row.scalar_count = 4;
            row.scalars = [
                f64::from(matches!(pipeline, Pipeline::Active(_))),
                inferences as f64,
                f64::from(requested),
                f64::from(config.backend == model::Backend::Viplite),
            ];
            status.publish(row)?;
            next_status = Instant::now() + Duration::from_secs(1);
        }
        firefly_observability::pump_log_ipc(&log_ipc);
        std::thread::sleep(Duration::from_millis(10));
    }
    drop(pipeline);
    firefly_observability::pump_log_ipc(&log_ipc);
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;
    use nalgebra::{Isometry3, Point3, Vector3};

    #[test]
    fn pad_feedback_recovers_height_and_offset_for_tilted_camera() {
        let mut settings = Config::default().tracking();
        settings.geometry.distortion = [0.; 5];
        let rotation = UnitQuaternion::from_euler_angles(0.18, -0.21, 0.7);
        let position = Vector3::new(-0.12, 0.09, 1.9);
        let camera = Isometry3::from_parts(position.into(), rotation) * settings.camera_in_body;
        let [w, h] = settings.geometry.marker_size;
        let [fx, fy, cx, cy] = settings.geometry.intrinsics;
        let corners = [[-w, -h], [w, -h], [w, h], [-w, h]].map(|[x, y]| {
            let p = camera.inverse_transform_point(&Point3::new(
                x / 2.,
                y / 2.,
                -settings.contact_offset_m,
            ));
            [fx * p.x / p.z + cx, fy * p.y / p.z + cy]
        });
        let outline = HOutline {
            rectangle: corners,
            corners,
        };
        let fix = pad_fix(&settings, 2., outline, rotation).unwrap();
        assert!((fix.position - position).norm() < 1e-8);
        assert_eq!(fix.timestamp, 2.);
    }
}
