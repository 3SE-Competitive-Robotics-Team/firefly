mod config;
mod fc_attitude;
mod frames;
mod imu;
mod landing_motion;
mod matrix;
mod matrix_status;
mod usb;

use std::path::PathBuf;
use std::sync::atomic::{AtomicBool, Ordering};
use std::thread;
use std::time::{Duration, Instant};

use fastrace::prelude::*;
use firefly_flight::ipc::airframe_to_params;
use firefly_flight::sticks::AngleDemand;
use firefly_flight::{
    Airframe, ArmingCheck, Command, ControlParams, Controller as MultirotorController, Event,
    FailsafeAction, FailsafeFlags, FlightFsm, FsmParams, Health, PositionSetpoint, QuadParams,
    QuadState, Reject,
};
use firefly_pubsub::activity::{ACTIVITY_TOPIC, ActivityReceiver, LANDING};
use firefly_pubsub::attitude::{ATTITUDE_TOPIC, AttitudeMessage};
use firefly_pubsub::command::{CommandMessage, kind as command_kind};
use firefly_pubsub::fc_status::{FC_STATUS_BUFFER_SIZE, FC_STATUS_TOPIC, FcStatusMessage};
use firefly_pubsub::landing::{
    LANDING_TARGET_TOPIC, LandingTargetMessage, PAD_ODOMETRY_TOPIC, PAD_REFERENCE_TOPIC,
};
use firefly_pubsub::node::{IpcNode, create_node};
use firefly_pubsub::odom::{CORRECTED_ODOM_TOPIC, ODOM_TOPIC, OdomMessage};
use firefly_pubsub::plant::{
    AIRFRAME_BUFFER_SIZE, AIRFRAME_TOPIC, AirframeMessage, PLANT_STATE_BUFFER_SIZE,
    PLANT_STATE_TOPIC, PlantStateMessage,
};
use firefly_pubsub::publish::Publisher;
use firefly_pubsub::reference::{REFERENCE_TOPIC, ReferenceMessage};
use firefly_pubsub::request::MissionRequest;
use firefly_pubsub::sticks::{STICKS_TOPIC, SticksMessage};
use firefly_pubsub::subscriber::Subscriber;
use firefly_pubsub::viz::{SCALARS_MAX, ScalarMessage, VizPublisher};
use iceoryx2_bb_posix::signal::{FetchableSignal, SignalGuard, SignalHandler};
use nalgebra::{Quaternion, UnitQuaternion, Vector3};

fn default_config() -> PathBuf {
    firefly_config::paths::config("pilot.toml")
}
/// 每拍末尾用于对齐截止时间的自旋窗口。
const SPIN_MARGIN: Duration = Duration::from_micros(150);
/// 里程计到达新鲜窗口（墙钟）；超时触发姿态降级。
const ODOM_STALE_LIMIT: Duration = Duration::from_millis(500);
/// Short H reacquisition bridge. IMU discontinuities immediately invalidate it.
const PAD_REACQUIRE_LIMIT: Duration = Duration::from_millis(3500);
/// IMU 陈旧阈值（墙钟）；陈旧则不得解锁。
const IMU_STALE_LIMIT: Duration = Duration::from_millis(50);
/// 参考流到达新鲜窗口（墙钟）；断流后由状态机的 `reference_timeout` 计时回落位置保持。
const REFERENCE_STALE_LIMIT: Duration = Duration::from_millis(500);
/// 落后节拍上限：连续落后超过这么多个周期就重新对齐（避免越追越紧）。
const MAX_LAG_TICKS: u32 = 10;
const STATUS_PERIOD: f64 = 0.1;
const STATS_PERIOD: f64 = 1.0;

static RUNNING: AtomicBool = AtomicBool::new(true);

/// 运行飞行控制循环
#[derive(usage_rs::Cli)]
#[usage(bin = "pilot")]
struct Arguments {
    /// 仿真使用 IPC 杆量接口
    #[usage(long)]
    simulation: bool,
    /// 应用配置文件
    #[usage(long)]
    config: Option<PathBuf>,
}

#[derive(Clone, Copy)]
struct Estimate {
    /// 状态的测量时间（秒）。
    timestamp: f64,
    position: Vector3<f32>,
    velocity: Vector3<f32>,
    /// 最近有效估计到达的墙钟时刻。
    received_at: Instant,
    initialized: bool,
}

struct PadInertial {
    measurement: Estimate,
    feedback: Estimate,
    epoch: u64,
    time: f64,
    impulse: Vector3<f64>,
}

impl PadInertial {
    /// Correct the inertial prediction at exposure time. A repeated observer pole
    /// keeps ten-hertz corner jitter out of the velocity feedback.
    fn correct(&mut self, measurement: Estimate) {
        let dt = (measurement.timestamp - self.measurement.timestamp) as f32;
        let delay = ((self.time - measurement.timestamp) as f32).max(0.);
        let pole = (-4.0 * dt).exp();
        let innovation =
            measurement.position - (self.feedback.position - self.feedback.velocity * delay);
        let dv = innovation * ((1. - pole).powi(2) / dt);
        self.feedback.position += innovation * (1. - pole * pole) + dv * delay;
        self.feedback.velocity += dv;
        self.measurement = measurement;
    }

    fn update(&mut self, sensors: imu::Snapshot) -> Option<Estimate> {
        if self.epoch != sensors.motion_epoch
            || self.measurement.received_at.elapsed() > PAD_REACQUIRE_LIMIT
            || !(0.0..=0.05).contains(&(sensors.timestamp - self.time))
        {
            return None;
        }
        let dt = (sensors.timestamp - self.time) as f32;
        let velocity = self.feedback.velocity + (sensors.impulse - self.impulse).cast::<f32>();
        self.feedback.position += (self.feedback.velocity + velocity) * (0.5 * dt);
        self.feedback.velocity = velocity;
        self.feedback.received_at = Instant::now();
        self.feedback.timestamp = sensors.timestamp;
        self.time = sensors.timestamp;
        self.impulse = sensors.impulse;
        Some(self.feedback)
    }
}

impl Estimate {
    fn from_odom(m: &OdomMessage, received_at: Instant) -> Option<Self> {
        let position = Vector3::new(
            m.position_x as f32,
            m.position_y as f32,
            m.position_z as f32,
        );
        let velocity = Vector3::new(
            m.velocity_x as f32,
            m.velocity_y as f32,
            m.velocity_z as f32,
        );
        (m.timestamp.is_finite()
            && position
                .iter()
                .chain(velocity.iter())
                .all(|v| v.is_finite()))
        .then_some(Self {
            timestamp: m.timestamp,
            position,
            velocity,
            received_at,
            initialized: m.is_initialized,
        })
    }

    fn fresh(self) -> bool {
        self.initialized && self.received_at.elapsed() <= ODOM_STALE_LIMIT
    }
}

#[derive(Default)]
struct Inputs {
    landing: Option<(LandingTargetMessage, Instant)>,
    /// 真值评测样本；控制与健康判据不得读取。
    plant: Option<(PlantStateMessage, Instant)>,
    vehicle: Option<(QuadParams, Airframe)>,
    estimate: Option<Estimate>,
    pad_estimate: Option<Estimate>,
    pad_inertial: Option<PadInertial>,
    pad_prediction: Option<Estimate>,
    pad_reference: Option<(ReferenceMessage, Instant)>,
    pad_requested: bool,
    pad_lease_started: Option<Instant>,
    pad_in_control: bool,
    frames: frames::ControlFrames,
    sensors: imu::Snapshot,
    vio: frames::VioPosition,
    level_from_fc: Option<UnitQuaternion<f32>>,
    /// 参考（位置/速度/偏航/偏航角速度）与到达墙钟时刻（判新鲜）。
    reference: Option<(ReferenceMessage, Instant)>,
    command: Option<ReceivedCommand>,
}

impl Inputs {
    fn update_pad_prediction(&mut self) {
        self.pad_prediction = None;
        let Some(measurement) = self.pad_estimate else {
            return;
        };
        let sensors = self.sensors;
        if let Some(filter) = &mut self.pad_inertial
            && filter.update(sensors).is_some()
        {
            if measurement.timestamp > filter.measurement.timestamp && measurement.fresh() {
                filter.correct(measurement);
            }
            self.pad_prediction = Some(filter.feedback);
        } else if measurement.fresh()
            && self
                .pad_inertial
                .as_ref()
                .is_none_or(|old| measurement.timestamp > old.measurement.timestamp)
        {
            self.pad_inertial = Some(PadInertial {
                measurement,
                feedback: measurement,
                epoch: sensors.motion_epoch,
                time: sensors.timestamp,
                impulse: sensors.impulse,
            });
            self.pad_prediction = Some(measurement);
        }
    }

    fn imu_time(&self) -> f64 {
        self.sensors.timestamp
    }

    fn odometry_alive(&self) -> bool {
        if self.pad_in_control {
            self.control_estimate().is_some_and(Estimate::fresh)
        } else {
            self.estimate.is_some_and(Estimate::fresh)
                && self.vio.fresh_or_waiting(self.imu_time())
                && self.level_from_fc.is_some()
        }
    }

    fn control_estimate(&self) -> Option<Estimate> {
        if self.pad_in_control {
            self.pad_prediction
                .or_else(|| self.pad_estimate.filter(|e| e.fresh()))
        } else {
            self.estimate
        }
    }

    fn receive_command(&mut self, message: &CommandMessage) {
        if self
            .command
            .is_none_or(|cur| message.sequence > cur.sequence)
        {
            self.command = Some(ReceivedCommand::from(message));
        }
    }
}

struct Ports {
    landing: Subscriber<LandingTargetMessage>,
    plant: Subscriber<PlantStateMessage>,
    airframe: Subscriber<AirframeMessage>,
    odom: Subscriber<OdomMessage>,
    pad_odom: Subscriber<OdomMessage>,
    corrected: Subscriber<OdomMessage>,
    vio: Subscriber<AttitudeMessage>,
    reference: Subscriber<ReferenceMessage>,
    pad_reference: Subscriber<ReferenceMessage>,
    command: Subscriber<CommandMessage>,
    sticks: Publisher<SticksMessage>,
    status: Publisher<FcStatusMessage>,
    viz: VizPublisher,
}

impl Ports {
    fn open(node: &IpcNode) -> Result<Self, firefly_error::Error> {
        Ok(Self {
            landing: Subscriber::with_topic(node, LANDING_TARGET_TOPIC)?,
            plant: Subscriber::with_topic_and_buffer(
                node,
                PLANT_STATE_TOPIC,
                PLANT_STATE_BUFFER_SIZE,
            )?,
            airframe: Subscriber::with_topic_and_buffer(
                node,
                AIRFRAME_TOPIC,
                AIRFRAME_BUFFER_SIZE,
            )?,
            odom: Subscriber::with_topic(node, ODOM_TOPIC)?,
            pad_odom: Subscriber::with_topic(node, PAD_ODOMETRY_TOPIC)?,
            corrected: Subscriber::with_topic(node, CORRECTED_ODOM_TOPIC)?,
            vio: Subscriber::with_topic(node, ATTITUDE_TOPIC)?,
            reference: Subscriber::with_topic(node, REFERENCE_TOPIC)?,
            pad_reference: Subscriber::with_topic(node, PAD_REFERENCE_TOPIC)?,
            command: CommandMessage::subscriber(node)?,
            sticks: Publisher::with_topic_and_buffer(
                node,
                STICKS_TOPIC,
                Some(firefly_pubsub::sticks::STICKS_BUFFER_SIZE),
            )?,
            status: Publisher::with_topic_buffer_publishers(
                node,
                FC_STATUS_TOPIC,
                Some(FC_STATUS_BUFFER_SIZE),
                Some(1),
            )?,
            viz: VizPublisher::new(node)?,
        })
    }

    fn viz_ref(&self) -> &VizPublisher {
        &self.viz
    }

    /// 非阻塞排空控制输入，保留每个话题的最新有效消息。
    fn drain(&self, inputs: &mut Inputs, disarmed: bool) -> Result<(), firefly_error::Error> {
        while let Some(sample) = self.landing.receive()? {
            if sample.timestamp.is_finite()
                && inputs
                    .landing
                    .is_none_or(|(old, _)| sample.timestamp > old.timestamp)
            {
                inputs.landing = Some((*sample, Instant::now()));
            }
        }
        while let Some(sample) = self.vio.receive()? {
            if (disarmed || inputs.pad_requested) && inputs.vio.session_changed(sample.session) {
                inputs.vio = frames::VioPosition::default();
                inputs.frames = frames::ControlFrames::default();
                inputs.estimate = None;
                inputs.level_from_fc = None;
            }
            if inputs.vio.observe(&sample, Instant::now()) {
                inputs.level_from_fc = None;
            }
        }
        while let Some(sample) = self.plant.receive()? {
            inputs.plant = Some((*sample, Instant::now()));
        }
        while let Some(sample) = self.airframe.receive()? {
            inputs.vehicle = Some(airframe_to_params(&sample));
        }
        self.drain_odometry(inputs)?;
        while let Some(sample) = self.pad_odom.receive()? {
            if inputs
                .pad_estimate
                .is_none_or(|old| sample.timestamp > old.timestamp)
                && let Some(estimate) = Estimate::from_odom(&sample, Instant::now())
            {
                inputs.pad_estimate = Some(estimate);
            }
        }
        drain_reference(&self.reference, &mut inputs.reference)?;
        drain_reference(&self.pad_reference, &mut inputs.pad_reference)?;
        inputs.pad_in_control = inputs.pad_requested
            && (inputs.pad_in_control
                || inputs
                    .pad_estimate
                    .zip(inputs.pad_reference)
                    .is_some_and(|(pose, (r, at))| {
                        pose.fresh()
                            && inputs.pad_lease_started.is_some_and(|start| at >= start)
                            && at.elapsed() <= IMU_STALE_LIMIT
                            && (pose.timestamp - r.timestamp).abs() <= 0.15
                    }));
        while let Some(sample) = self.command.receive()? {
            inputs.receive_command(&sample);
        }
        Ok(())
    }

    fn drain_odometry(&self, inputs: &mut Inputs) -> Result<(), firefly_error::Error> {
        while let Some(sample) = self.odom.receive()? {
            let m = *sample;
            let received_at = Instant::now();
            if !m.is_initialized
                && m.timestamp.is_finite()
                && let Some(estimate) = inputs
                    .estimate
                    .as_mut()
                    .filter(|e| m.timestamp > e.timestamp)
            {
                estimate.initialized = false;
            }
            if !inputs.frames.observe_odom(&m, received_at) {
                continue;
            }
            if let Some(estimate) = Estimate::from_odom(&m, received_at) {
                inputs.estimate = Some(estimate);
            }
        }
        while let Some(sample) = self.corrected.receive()? {
            inputs.frames.observe_corrected(*sample, Instant::now());
        }
        Ok(())
    }
}

fn drain_reference(
    subscriber: &Subscriber<ReferenceMessage>,
    latest: &mut Option<(ReferenceMessage, Instant)>,
) -> firefly_error::Result<()> {
    while let Some(sample) = subscriber.receive()? {
        if valid_reference(&sample)
            && sample.timestamp >= 0.
            && latest.is_none_or(|(old, _)| sample.timestamp > old.timestamp)
        {
            *latest = Some((*sample, Instant::now()));
        }
    }
    Ok(())
}

fn valid_reference(m: &ReferenceMessage) -> bool {
    [
        m.timestamp,
        m.position_x,
        m.position_y,
        m.position_z,
        m.velocity_x,
        m.velocity_y,
        m.velocity_z,
        m.yaw,
        m.yaw_dot,
    ]
    .iter()
    .all(|v| v.is_finite())
}

fn health_of(inputs: &Inputs) -> Health {
    let imu = inputs
        .sensors
        .imu
        .filter(|s| s.ready && s.received.elapsed() <= IMU_STALE_LIMIT);
    Health {
        estimator_ready: inputs.sensors.attitude.fresh(inputs.imu_time()).is_some(),
        airframe_ready: inputs.vehicle.is_some(),
        attitude_session_ok: inputs.sensors.attitude.session_ok(),
        landing_thrust_low: false,
        landing_horizontal: firefly_flight::LandingHorizontalMotion::Unavailable,
        landing_motion_low: imu.is_some_and(|s| {
            (s.specific_force - f64::from(firefly_flight::G)).abs() < 1. && s.rate.norm() < 0.15
        }),
        odometry_alive: inputs.odometry_alive(),
        imu_alive: imu.is_some(),
    }
}

/// 参考外推上限（仿真秒）：超过就认为参考流本身有问题，不做外推。
const REFERENCE_EXTRAPOLATE_LIMIT_S: f64 = 0.3;
/// 为 `Track` 模式提供位置参考。样本过期时返回 `None`，由状态机计算失联时长。
fn fresh_reference(inputs: &Inputs) -> Option<(PositionSetpoint, Option<f64>)> {
    let (msg, at) = if inputs.pad_in_control {
        inputs.pad_reference
    } else {
        inputs.reference
    }?;
    if at.elapsed() > REFERENCE_STALE_LIMIT {
        return None;
    }
    let now_sim = if inputs.sensors.count > 0 {
        inputs.imu_time()
    } else {
        msg.timestamp
    };
    let age = now_sim - msg.timestamp;
    let dt = age.clamp(0.0, REFERENCE_EXTRAPOLATE_LIMIT_S);
    let converted = if inputs.pad_in_control {
        frames::ControlFrames::default().reference(&msg, Instant::now(), ODOM_STALE_LIMIT, dt)
    } else {
        inputs
            .frames
            .reference(&msg, Instant::now(), ODOM_STALE_LIMIT, dt)
    }?;
    let tracked_goal = (!inputs.pad_in_control
        && (-0.1..=REFERENCE_EXTRAPOLATE_LIMIT_S).contains(&age)
        && msg.goal_timestamp.is_finite()
        && msg.goal_timestamp > 0.)
        .then_some(msg.goal_timestamp);
    Some((converted, tracked_goal))
}

#[derive(Clone, Copy)]
struct ReceivedCommand {
    sequence: u64,
    /// 未知编码也参与序号去重，消费时报告一次。
    command: Result<Command, u8>,
}

impl From<&CommandMessage> for ReceivedCommand {
    fn from(msg: &CommandMessage) -> Self {
        let command = match msg.kind {
            command_kind::ARM => Ok(Command::Arm),
            command_kind::DISARM => Ok(Command::Disarm),
            command_kind::TAKEOFF => Ok(Command::Takeoff {
                altitude: msg.altitude as f32,
            }),
            command_kind::HOLD => Ok(Command::Hold),
            command_kind::TRACK => Ok(Command::Track),
            command_kind::LAND => Ok(Command::Land),
            command_kind::PRECISION_LAND => Ok(Command::PrecisionLand),
            unknown => Err(unknown),
        };
        Self {
            sequence: msg.sequence,
            command,
        }
    }
}

fn report_event(event: Event, health: Health, inputs: &Inputs) {
    match event {
        Event::None => {}
        Event::Transition { from, to } => log::info!("模式 {} → {}", from.name(), to.name()),
        Event::FailsafeEstimatorLost => {
            log::error!(
                "状态估计失效保护 t={:.3} attitude_ready={} session_ok={} odometry_alive={} imu_alive={} pad={} odom_age_s={:?} aligned={} vio_ages_s={:?}",
                inputs.imu_time(),
                health.estimator_ready,
                health.attitude_session_ok,
                health.odometry_alive,
                health.imu_alive,
                inputs.pad_in_control,
                inputs
                    .control_estimate()
                    .map(|s| s.received_at.elapsed().as_secs_f64()),
                inputs.level_from_fc.is_some(),
                inputs.vio.ages(inputs.imu_time())
            );
        }
        Event::FailsafeReferenceLost => {
            log::warn!("失效保护：参考流或降落目标失效 → 位置保持");
        }
    }
}

/// 已消费命令的单调序号；拒绝执行的命令同样只消费一次。
#[derive(Default)]
struct CommandSequence(u64);

impl CommandSequence {
    fn is_new(&self, sequence: u64) -> bool {
        sequence > self.0
    }

    fn consume(&mut self, sequence: u64) -> bool {
        if !self.is_new(sequence) {
            return false;
        }
        self.0 = sequence;
        true
    }
}

struct Controller {
    pad_in_control: bool,
    ground_session: Option<u64>,
    /// Ground height in odometry, measured against the calibrated H contact plane.
    odom_ground_from_pad: Option<f32>,
    landing_motion: landing_motion::Observer,
    contact_sample: Option<[f64; 4]>,
    team: u32,
    landing_identity: Option<(u64, f64)>,
    /// 最近一次有效飞控姿态，用于锁存降级航向。
    attitude: UnitQuaternion<f32>,
    attitude_ready: bool,
    position_error: Vector3<f32>,
    position_target: Vector3<f32>,
    fsm: FlightFsm,
    /// 已执行的最大指令序号（重复投递去重）。
    commands: CommandSequence,
    /// 相对起飞点高度（m；最近一 tick 的估计高度，进日志与 rrd）。
    altitude: f32,
    last_status: f64,
    status_sequence: u64,
    last_thrust: Option<f32>,
    can_disarm: bool,
    tracked_odom_goal: Option<f64>,
    /// 最近一次控制使用的机体系角速度（FLU，rad/s），供诊断。
    ang_vel: Option<Vector3<f32>>,
    multirotor: MultirotorController,
    /// 解锁前首个失败项的位掩码（未解锁时有效）。
    arming_failed: u32,
    failsafe_flags: FailsafeFlags,
    failsafe_action: FailsafeAction,
}

impl Controller {
    fn new(fsm: FsmParams, params: ControlParams) -> Self {
        Self {
            pad_in_control: false,
            ground_session: None,
            odom_ground_from_pad: None,
            landing_motion: landing_motion::Observer::default(),
            contact_sample: None,
            team: firefly_config::game::Team::Red.code(),
            landing_identity: None,
            attitude: UnitQuaternion::identity(),
            attitude_ready: false,
            position_error: Vector3::zeros(),
            position_target: Vector3::zeros(),
            fsm: FlightFsm::new(fsm),
            commands: CommandSequence::default(),
            altitude: 0.0,
            last_status: f64::NEG_INFINITY,
            status_sequence: 0,
            last_thrust: None,
            can_disarm: false,
            tracked_odom_goal: None,
            ang_vel: None,
            multirotor: MultirotorController::new(params),
            arming_failed: 0,
            failsafe_flags: FailsafeFlags::default(),
            failsafe_action: FailsafeAction::None,
        }
    }

    fn observe_contact(&mut self, inputs: &Inputs, state: &mut QuadState, health: &mut Health) {
        let ordinary_land = self.fsm.state() == firefly_flight::FlightState::Land
            && self.fsm.precision_stage().is_none();
        let motion = self.landing_motion.observe(
            inputs,
            self.fsm
                .state()
                .motors_enabled()
                .then(|| self.fsm.altitude_above_origin(state)),
        );
        if !ordinary_land {
            self.contact_sample = None;
            return;
        }
        health.landing_horizontal = motion;
        let (source, speed) = match health.landing_horizontal {
            firefly_flight::LandingHorizontalMotion::Unavailable => (0., -1.),
            firefly_flight::LandingHorizontalMotion::Odometry => (1., state.velocity.xy().norm()),
            firefly_flight::LandingHorizontalMotion::InertialSpeed(v) => {
                if let Some(vertical) = self.landing_motion.vertical() {
                    state.position.z = vertical.z;
                    state.velocity.z = vertical.vz;
                }
                if health.landing_thrust_low
                    && self.fsm.may_unload(state, *health)
                    && let Some(ground_z) = self.fsm.origin_z()
                {
                    self.landing_motion.observe_support(ground_z);
                }
                (2., v)
            }
        };
        self.contact_sample = Some([
            source,
            f64::from(speed),
            f64::from(health.landing_motion_low),
            f64::from(health.landing_thrust_low),
        ]);
    }

    fn landing_collective(&self, state: &QuadState, health: Health, demand: f32, dt: f32) -> f32 {
        if self.fsm.may_unload(state, health) {
            self.multirotor
                .unload_collective(demand, self.last_thrust, dt)
        } else {
            demand
        }
    }

    fn update_feedback_frame(&mut self, inputs: &Inputs, state: &QuadState) {
        if self.fsm.state().motors_enabled() {
            if inputs.pad_in_control && !self.pad_in_control {
                self.odom_ground_from_pad = self.fsm.origin_z();
                self.fsm.rebase_position_feedback(0., state);
            }
            if (inputs.pad_in_control || self.pad_in_control)
                && let (Some(odom), Some(pad)) = (inputs.estimate, inputs.pad_estimate)
                && odom.fresh()
                && pad.fresh()
                && (0.0..=0.15).contains(&(odom.timestamp - pad.timestamp))
                && let Some(height) = inputs.frames.height_at(pad.timestamp)
            {
                self.odom_ground_from_pad = Some(height - pad.position.z);
            }
            if self.pad_in_control
                && !inputs.pad_in_control
                && let Some(ground) = self.odom_ground_from_pad.take()
            {
                self.fsm.rebase_position_feedback(ground, state);
            }
        } else {
            self.odom_ground_from_pad = None;
        }
        self.pad_in_control = inputs.pad_in_control;
    }

    fn update_ground_session(&mut self, inputs: &Inputs, health: Health, state: &QuadState) {
        if self.fsm.state() == firefly_flight::FlightState::Disarmed
            && !inputs.pad_in_control
            && health.landing_motion_low
            && health.odometry_alive
            && let Some(vio) = inputs.vio.fresh(inputs.imu_time())
            && self.ground_session != Some(vio.session)
            && inputs
                .estimate
                .is_some_and(|odom| (odom.timestamp - vio.timestamp).abs() <= 0.05)
        {
            self.fsm.rebase_position_feedback(state.position.z, state);
            self.ground_session = Some(vio.session);
        }
    }

    /// 位置失联时沿用飞控姿态维持水平和锁存航向。
    fn demand(&mut self, inputs: &Inputs, dt: f32) -> Option<AngleDemand> {
        self.tracked_odom_goal = None;
        let mut health = health_of(inputs);
        if self.fsm.state() == firefly_flight::FlightState::Disarmed
            && inputs.pad_requested
            && !inputs.pad_in_control
        {
            health.odometry_alive = false;
        }
        health.landing_thrust_low = self
            .last_thrust
            .is_some_and(|value| self.multirotor.low_collective(value));
        self.observe_attitude(inputs);
        let (position, velocity) = inputs
            .control_estimate()
            .map_or((Vector3::zeros(), Vector3::zeros()), |est| {
                (est.position, est.velocity)
            });
        self.ang_vel = inputs
            .sensors
            .imu
            .filter(|_| health.imu_alive)
            .map(|s| s.rate);
        let mut state = QuadState {
            position,
            velocity,
            attitude: self.attitude,
            ang_vel: self.ang_vel.unwrap_or_default(),
        };
        self.update_feedback_frame(inputs, &state);
        self.update_ground_session(inputs, health, &state);
        self.can_disarm = health.odometry_alive
            && (!inputs.pad_in_control || inputs.pad_estimate.is_some_and(Estimate::fresh))
            && self.fsm.on_ground(&state);
        self.arming_failed = if self.fsm.state().motors_enabled() {
            0
        } else {
            self.fsm
                .arming_check(health, &state)
                .err()
                .map_or(0, ArmingCheck::bit)
        };
        self.observe_landing(inputs);
        self.apply_command(inputs, health, &state);
        self.observe_contact(inputs, &mut state, &mut health);
        let (reference, goal) = fresh_reference(inputs).unzip();
        let out = self.fsm.update(dt, &state, reference.as_ref(), health);
        self.failsafe_flags = out.flags;
        self.failsafe_action = out.failsafe;
        self.position_target = out.setpoint.position;
        self.position_error = out.setpoint.position - state.position;
        report_event(out.event, health, inputs);
        self.altitude = self.fsm.altitude_above_origin(&state);
        if !out.motors_enabled || !health.imu_alive || !self.attitude_ready {
            self.multirotor.reset();
            self.last_thrust = None;
            return None;
        }
        let (quad, airframe) = inputs.vehicle?;
        self.multirotor.set_airframe(&quad, &airframe);
        let (roll, pitch, yaw, thrust, feedforward) =
            if self.fsm.state() == firefly_flight::FlightState::AttitudeFallback {
                (0., 0., out.setpoint.yaw, self.multirotor.hover_thrust, 0.)
            } else {
                if !health.estimator_ready || !health.odometry_alive {
                    return None;
                }
                let target = self.multirotor.position_demand(
                    &state,
                    &out.setpoint,
                    dt,
                    self.fsm.ground_contact_candidate(&state),
                );
                let (roll, pitch, yaw) =
                    firefly_flight::multirotor::frames::attitude_from_frd_ned(target.q_d)
                        .euler_angles();
                (
                    roll,
                    pitch,
                    yaw,
                    -target.thrust_body.z,
                    -target.yaw_sp_move_rate,
                )
            };
        let thrust = self.landing_collective(&state, health, thrust, dt);
        let error = firefly_flight::multirotor::frames::wrap_pi(yaw - state.yaw());
        self.last_thrust = Some(thrust);
        self.tracked_odom_goal = goal
            .flatten()
            .filter(|_| self.fsm.state() == firefly_flight::FlightState::Track);
        Some(AngleDemand {
            roll,
            pitch,
            yaw_rate: feedforward + 2. * error,
            thrust,
        })
    }

    fn observe_landing(&mut self, inputs: &Inputs) {
        let landing = inputs.landing.and_then(|(message, received)| {
            let imu_time = inputs.imu_time();
            let age = imu_time - message.timestamp;
            (message.valid == 1
                && message.team == self.team
                && received.elapsed() <= Duration::from_millis(250)
                && (0.0..=0.25).contains(&age)
                && message.reprojection_px.is_finite()
                && (0.0..=2.).contains(&message.reprojection_px)
                && message.confidence.is_finite()
                && (0.5..=1.0).contains(&message.confidence)
                && inputs
                    .vio
                    .fresh(imu_time)
                    .is_some_and(|visual| visual.session == message.session))
            .then_some(Vector3::from(message.position).cast::<f32>())
        });
        let identity = inputs
            .landing
            .map(|(message, _)| (message.session, message.timestamp));
        if landing.is_none() || identity != self.landing_identity {
            self.fsm.observe_landing_target(landing);
            self.landing_identity = identity;
        }
    }

    /// 每 tick 发布控制；启动等待期的零推力允许仿真推进并产生初始化测量。
    fn step(
        &mut self,
        ports: &Ports,
        inputs: &Inputs,
        dt: f32,
        stats: &mut Stats,
    ) -> Result<(), firefly_error::Error> {
        let demand = self.demand(inputs, dt).and_then(AngleDemand::channels);
        let imu_time = inputs.imu_time();
        let sticks = demand.map(|channels| SticksMessage {
            state_time: imu_time,
            channels,
        });
        ports.sticks.publish(sticks.unwrap_or(SticksMessage {
            state_time: imu_time,
            channels: [1500, 1500, 1500, 1000],
        }))?;
        stats.published += 1;
        if imu_time - self.last_status < STATUS_PERIOD {
            return Ok(());
        }
        self.last_status = imu_time;
        ports.status.publish(FcStatusMessage {
            timestamp: imu_time,
            sequence: self.status_sequence,
            mode: self.fsm.state().code(),
            can_arm: u8::from(
                self.fsm.state() == firefly_flight::FlightState::Disarmed
                    && self.arming_failed == 0,
            ),
            can_disarm: u8::from(self.can_disarm),
            pad_command_timestamp: inputs
                .pad_reference
                .filter(|_| inputs.pad_in_control)
                .map_or(0., |(r, _)| r.goal_timestamp),
            tracked_odom_goal: demand.and(self.tracked_odom_goal).unwrap_or(0.),
        })?;
        self.status_sequence = self.status_sequence.wrapping_add(1);
        let truth = inputs.plant.map(|(plant, _)| {
            UnitQuaternion::new_normalize(Quaternion::new(
                plant.quat_w as f32,
                plant.quat_x as f32,
                plant.quat_y as f32,
                plant.quat_z as f32,
            ))
        });
        self.publish_viz(ports, imu_time, truth);
        Ok(())
    }

    /// 每个序号只处理一次。遇到未知编码或状态机拒绝指令时，记录原因。
    fn apply_command(&mut self, inputs: &Inputs, health: Health, state: &QuadState) {
        let Some(msg) = inputs.command else { return };
        if !self.commands.consume(msg.sequence) {
            return;
        }
        let cmd = match msg.command {
            Ok(cmd) => cmd,
            Err(kind) => {
                log::warn!("未知指令编码 {kind}（已忽略）");
                return;
            }
        };
        if cmd == Command::Disarm && self.pad_in_control && !self.can_disarm {
            log::warn!("Pad 上锁等待新鲜测高和飞控地面确认");
            return;
        }
        match self.fsm.command(cmd, health, state) {
            Ok(event) => {
                log::info!("指令 {cmd:?} → {}", self.fsm.state().name());
                report_event(event, health, inputs);
            }
            Err(Reject::Arming(check)) => {
                log::warn!("指令 {cmd:?} 被拒：{}（{}）", check.name(), check.reason());
            }
            Err(reject) => log::warn!("指令 {cmd:?} 被拒：{}", reject.reason()),
        }
    }

    fn observe_attitude(&mut self, inputs: &Inputs) {
        let was_ready = self.attitude_ready;
        let attitude = inputs.sensors.attitude.fresh(inputs.imu_time());
        self.attitude_ready = attitude.is_some();
        if let Some(sample) = attitude {
            self.attitude = inputs
                .level_from_fc
                .filter(|_| !inputs.pad_in_control)
                .map_or(sample.rotation, |offset| offset * sample.rotation);
        }
        if was_ready != self.attitude_ready {
            log::info!(
                "姿态源 {}，IMU 时间 {:.3}，FC 采样年龄 {:?} s，到达年龄 {:?}",
                self.attitude_source(),
                inputs.imu_time(),
                inputs
                    .sensors
                    .attitude
                    .timestamp()
                    .map(|t| inputs.imu_time() - t),
                inputs.sensors.attitude.reception_age()
            );
        }
    }

    fn attitude_source(&self) -> &'static str {
        if self.attitude_ready {
            "飞控上报"
        } else {
            "不可用"
        }
    }

    fn publish_viz(
        &self,
        ports: &Ports,
        sim_time: f64,
        plant_attitude: Option<UnitQuaternion<f32>>,
    ) {
        let precision = match self.fsm.precision_stage() {
            None => 0.,
            Some(firefly_flight::precision::PrecisionStage::Align) => 1.,
            Some(firefly_flight::precision::PrecisionStage::Descend) => 2.,
            Some(firefly_flight::precision::PrecisionStage::Final) => 3.,
            Some(firefly_flight::precision::PrecisionStage::Reacquire) => 4.,
        };
        if let Some(sample) = self.contact_sample {
            publish_scalars(
                ports.viz_ref(),
                sim_time,
                "fc/debug/landing_contact",
                &sample,
            );
        }
        publish_scalars(
            ports.viz_ref(),
            sim_time,
            "fc/debug/precision",
            &[precision],
        );
        publish_scalars(
            ports.viz_ref(),
            sim_time,
            "fc/imu/source",
            &[f64::from(self.attitude_ready)],
        );
        publish_scalars(
            ports.viz_ref(),
            sim_time,
            "fc/debug/position_target_odom",
            self.position_target.cast::<f64>().as_slice(),
        );
        publish_scalars(
            ports.viz_ref(),
            sim_time,
            "fc/debug/position_error_odom",
            self.position_error.cast::<f64>().as_slice(),
        );

        if self.attitude_ready {
            self.publish_attitude_viz(ports, sim_time, plant_attitude);
        }
        let vertical = self.multirotor.debug_vertical();
        publish_scalars(
            ports.viz_ref(),
            sim_time,
            "fc/debug/vertical_ned",
            &[
                f64::from(vertical[0]),
                f64::from(vertical[1]),
                f64::from(vertical[2]),
                f64::from(vertical[3]),
            ],
        );
        if let Some(rate) = self.ang_vel {
            publish_scalars(
                ports.viz_ref(),
                sim_time,
                "fc/debug/rate_flu",
                rate.cast::<f64>().as_slice(),
            );
        }
        publish_scalars(
            ports.viz_ref(),
            sim_time,
            "fc/debug/hover_thrust",
            &[f64::from(self.multirotor.hover_thrust)],
        );
        publish_scalars(
            ports.viz_ref(),
            sim_time,
            "fc/arming/failed",
            &[f64::from(self.arming_failed)],
        );
        publish_scalars(
            ports.viz_ref(),
            sim_time,
            "fc/failsafe/flags",
            &[f64::from(self.failsafe_flags.bits())],
        );
        publish_scalars(
            ports.viz_ref(),
            sim_time,
            "fc/failsafe/action",
            &[f64::from(self.failsafe_action.code())],
        );
        publish_scalars(
            ports.viz_ref(),
            sim_time,
            "fc/debug/altitude",
            &[f64::from(self.altitude)],
        );
    }

    fn publish_attitude_viz(
        &self,
        ports: &Ports,
        sim_time: f64,
        truth: Option<UnitQuaternion<f32>>,
    ) {
        let viz = ports.viz_ref();
        let attitude = self.attitude;
        publish_scalars(
            viz,
            sim_time,
            "fc/imu/quaternion_xyzw",
            attitude.coords.cast::<f64>().as_slice(),
        );
        let tilt = (attitude * Vector3::z())
            .z
            .clamp(-1., 1.)
            .acos()
            .to_degrees();
        publish_scalars(viz, sim_time, "fc/debug/tilt_deg", &[f64::from(tilt)]);
        if let Some(truth) = truth {
            let error = (attitude.inverse() * Vector3::z())
                .angle(&(truth.inverse() * Vector3::z()))
                .to_degrees();
            publish_scalars(viz, sim_time, "fc/debug/tilt_err_deg", &[f64::from(error)]);
        }
    }
}

#[derive(Default)]
struct Stats {
    ticks: u64,
    published: u64,
    late: u64,
    imu: u64,
    max_late: Duration,
}

/// 节拍对齐：睡到 `next - SPIN_MARGIN`，余下自旋；落后则计数，落后过多重新对齐。
fn pace(next: &mut Instant, period: Duration, stats: &mut Stats) {
    let now = Instant::now();
    if *next > now {
        let remaining = *next - now;
        if remaining > SPIN_MARGIN {
            thread::sleep(remaining.saturating_sub(SPIN_MARGIN));
        }
        while Instant::now() < *next {
            std::hint::spin_loop();
        }
    } else {
        let late = now - *next;
        stats.late += 1;
        stats.max_late = stats.max_late.max(late);
        if late > period * MAX_LAG_TICKS {
            *next = now + period;
            return;
        }
    }
    *next += period;
}

fn publish_scalars(viz: &VizPublisher, t: f64, entity: &str, values: &[f64]) {
    let mut msg = ScalarMessage::base(t, entity);
    let count = values.len().min(SCALARS_MAX);
    msg.scalars[..count].copy_from_slice(&values[..count]);
    msg.scalar_count = count as u32;
    let _ = viz.publish(msg);
}

fn main() -> std::process::ExitCode {
    firefly_error::report("pilot", run_app())
}

/// 停机状态允许 IMU 静止窗口标定，且不沿用上一架次的 VIO 会话与后验。
/// 每架次在感知初始化时新建 VIO 会话。
fn sync_ground_state(
    inputs: &mut Inputs,
    worker: &imu::Worker,
    state: firefly_flight::FlightState,
) {
    let grounded = state == firefly_flight::FlightState::Disarmed;
    worker.grounded.store(grounded, Ordering::Relaxed);
    if grounded {
        inputs.vio = frames::VioPosition::default();
    }
}

fn run_app() -> firefly_error::Result<()> {
    let args = Arguments::parse();
    let config_path = args.config.unwrap_or_else(default_config);
    let cfg = firefly_config::startup::<config::PilotConfig>(
        &config_path,
        firefly_observability::init,
        config::PilotConfig::validate,
    )?;
    // 回调只写标志：信号上下文里不做日志/分配（异步信号安全）。
    let _signal_guard: SignalGuard = SignalHandler::register_multiple_signals(
        &vec![FetchableSignal::Interrupt, FetchableSignal::Terminate],
        &|_signal| {
            RUNNING.store(false, Ordering::Relaxed);
        },
    )
    .map_err(|e| {
        firefly_error::Error::caused_by(
            firefly_error::ErrorKind::Internal,
            "register shutdown signals",
            e,
        )
    })?;

    if !args.simulation {
        return usb::run(&cfg.device);
    }
    run_simulation(&cfg, &config_path)
}

fn run_simulation(
    cfg: &config::PilotConfig,
    config_path: &std::path::Path,
) -> firefly_error::Result<()> {
    let period = Duration::from_secs_f64(1.0 / cfg.rate_hz);
    let dt = (1.0 / cfg.rate_hz) as f32;
    let node = create_node()?;
    let ports = Ports::open(&node)?;
    let mut activity = ActivityReceiver::open(&node, ACTIVITY_TOPIC)?;
    let log_ipc = firefly_observability::init_ipc(&node, "pilot");
    log::info!(
        "飞控进程启动：{} Hz 控制环，配置 {}；初始 DISARMED，等 `Firefly/Command`",
        cfg.rate_hz,
        config_path.display()
    );

    let mut imu_worker = imu::Worker::spawn(firefly_imu::Options::default())?;
    let mut inputs = Inputs::default();
    let mut controller = Controller::new(cfg.fsm, cfg.control);
    controller.team = firefly_config::game::load()?.team.code();
    let mut stats = Stats::default();
    let mut window_start = Instant::now();
    let mut next = Instant::now() + period;

    while RUNNING.load(Ordering::Relaxed) {
        let requested = activity.poll(LANDING)?;
        if requested != inputs.pad_requested {
            inputs.pad_lease_started = requested.then(Instant::now);
        }
        inputs.pad_requested = requested;
        ports.drain(
            &mut inputs,
            controller.fsm.state() == firefly_flight::FlightState::Disarmed,
        )?;
        if let Some(snapshot) = imu_worker.snapshot() {
            stats.imu += snapshot.count.saturating_sub(inputs.sensors.count);
            inputs.sensors = snapshot;
        }
        inputs.update_pad_prediction();
        if inputs.level_from_fc.is_none()
            && inputs.estimate.is_some_and(|estimate| estimate.initialized)
            && let Some(attitude) = inputs.sensors.attitude.fresh(inputs.imu_time())
        {
            inputs.level_from_fc = inputs.frames.level_from_fc(attitude);
        }
        controller.step(&ports, &inputs, dt, &mut stats)?;
        sync_ground_state(&mut inputs, &imu_worker, controller.fsm.state());
        firefly_observability::pump_log_ipc(&log_ipc);
        stats.ticks += 1;
        pace(&mut next, period, &mut stats);

        let window = window_start.elapsed();
        if window >= Duration::from_secs_f64(STATS_PERIOD) {
            let sim_time = inputs.imu_time();
            let root = Span::root("pilot-stats", SpanContext::random().sampled(false));
            let _guard = root.set_local_parent();
            log::info!(
                "t={:.2} 状态 {}（高度 {:.2} m），指令 {} 条（{:.0} Hz），tick {}，晚到 {:.1}%（最大 {:.2} ms），IMU {:.0} Hz，姿态源 {}",
                sim_time,
                controller.fsm.state().name(),
                controller.altitude,
                stats.published,
                stats.published as f64 / window.as_secs_f64(),
                stats.ticks,
                stats.late as f64 / stats.ticks.max(1) as f64 * 100.0,
                stats.max_late.as_secs_f64() * 1e3,
                stats.imu as f64 / window.as_secs_f64(),
                controller.attitude_source(),
            );
            publish_scalars(
                &ports.viz,
                sim_time,
                "fc/imu/health",
                &[
                    f64::from(controller.attitude_ready),
                    f64::from(inputs.sensors.attitude.session_ok()),
                    inputs
                        .sensors
                        .attitude
                        .timestamp()
                        .map_or(-1., |stamp| sim_time - stamp),
                ],
            );
            window_start = Instant::now();
            stats = Stats::default();
        }
    }

    firefly_observability::pump_log_ipc(&log_ipc);
    let sim_time = inputs.imu_time();
    log::info!(
        "飞控进程退出（t={sim_time:.2}，状态 {}）",
        controller.fsm.state().name()
    );
    imu_worker.finish()
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn received_commands_decode_their_payloads() {
        for (kind, expected) in [
            (command_kind::ARM, Ok(Command::Arm)),
            (command_kind::DISARM, Ok(Command::Disarm)),
            (
                command_kind::TAKEOFF,
                Ok(Command::Takeoff { altitude: 1.75 }),
            ),
            (command_kind::HOLD, Ok(Command::Hold)),
            (command_kind::TRACK, Ok(Command::Track)),
            (command_kind::LAND, Ok(Command::Land)),
            (command_kind::PRECISION_LAND, Ok(Command::PrecisionLand)),
            (255, Err(255)),
        ] {
            let received = ReceivedCommand::from(&CommandMessage {
                kind,
                sequence: 42,
                altitude: 1.75,
                ..Default::default()
            });
            assert_eq!(received.sequence, 42);
            assert_eq!(received.command, expected);
        }
    }

    #[test]
    fn newest_unknown_command_supersedes_pending_and_replayed_commands() {
        let mut controller = Controller::new(FsmParams::default(), ControlParams::default());
        let mut inputs = sensor_inputs();
        for (sequence, kind) in [
            (1, command_kind::ARM),
            (2, 255),
            (1, command_kind::ARM),
            (2, command_kind::ARM),
        ] {
            inputs.receive_command(&CommandMessage {
                sequence,
                kind,
                ..Default::default()
            });
        }
        controller.demand(&inputs, 0.001);
        assert_eq!(
            controller.fsm.state(),
            firefly_flight::FlightState::Disarmed
        );
        assert!(!controller.commands.is_new(2));
        inputs.receive_command(&CommandMessage {
            sequence: 3,
            kind: command_kind::ARM,
            ..Default::default()
        });
        controller.demand(&inputs, 0.001);
        assert_eq!(
            controller.fsm.state(),
            firefly_flight::FlightState::ArmedGrounded
        );
    }

    #[test]
    fn command_sequences_are_consumed_once_even_at_the_limit() {
        let mut sequence = super::CommandSequence::default();
        assert!(!sequence.consume(0));
        assert!(sequence.consume(3));
        assert!(!sequence.consume(3));
        assert!(!sequence.consume(2));
        assert!(sequence.consume(u64::MAX));
        assert!(!sequence.consume(u64::MAX));
        assert!(!sequence.consume(1));
    }

    #[test]
    fn stale_grounded_estimator_cannot_start_hover_thrust() {
        let mut controller = Controller::new(FsmParams::default(), ControlParams::default());
        let mut inputs = sensor_inputs();
        inputs.command = Some(ReceivedCommand {
            command: Ok(Command::Arm),
            sequence: 1,
        });
        controller.demand(&inputs, 0.001);
        inputs.estimate.as_mut().unwrap().initialized = false;
        assert_eq!(
            controller
                .demand(&inputs, 0.001)
                .and_then(AngleDemand::channels),
            None
        );
        assert_eq!(
            controller.fsm.state(),
            firefly_flight::FlightState::Disarmed
        );
    }

    fn visual_sample(time: f64, stereo_landmarks: u32) -> AttitudeMessage {
        AttitudeMessage {
            timestamp: time,
            posterior_time: time,
            session: 7,
            quat_xyzw: UnitQuaternion::from_euler_angles(0., 0., -0.6)
                .coords
                .into(),
            angular_velocity: [0.; 3],
            gyro_bias: [0.; 3],
            stereo_landmarks,
        }
    }

    fn fc_samples(time: f64, yaw: f64) -> fc_attitude::FcAttitude {
        let mut stream = fc_attitude::FcAttitude::default();
        let rotation = UnitQuaternion::from_euler_angles(0., 0., yaw);
        for sequence in 0u32..=2 {
            stream.observe(
                firefly_pubsub::attitude::FcAttitudeMessage::new(
                    time - f64::from(2 - sequence) * 0.01,
                    9,
                    u64::from(sequence),
                    rotation.coords.into(),
                ),
                Instant::now(),
            );
        }
        stream
    }

    fn sensor_inputs() -> Inputs {
        let time = 1.;
        let mut vio = frames::VioPosition::default();
        vio.observe(&visual_sample(time, 12), Instant::now());
        Inputs {
            vio,
            level_from_fc: Some(UnitQuaternion::identity()),
            sensors: imu::Snapshot {
                attitude: fc_samples(time, 1.8),
                timestamp: time,
                imu: Some(imu::Sample {
                    received: Instant::now(),
                    rate: Vector3::zeros(),
                    specific_force: f64::from(firefly_flight::G),
                    ready: true,
                }),
                ..imu::Snapshot::default()
            },
            vehicle: Some((QuadParams::default(), Airframe::default())),
            estimate: Some(Estimate {
                timestamp: time,
                position: Vector3::zeros(),
                velocity: Vector3::zeros(),
                initialized: true,
                received_at: Instant::now(),
            }),
            ..Inputs::default()
        }
    }

    #[test]
    fn blind_landing_uses_recent_visual_speed_and_independent_imu_change() {
        use firefly_flight::LandingHorizontalMotion::*;
        let mut inputs = sensor_inputs();
        let mut observer = landing_motion::Observer::default();
        inputs.estimate.as_mut().unwrap().velocity.x = 0.03;
        inputs.estimate.as_mut().unwrap().position.z = 0.12;
        inputs.estimate.as_mut().unwrap().velocity.z = -0.2;
        assert!(matches!(observer.observe(&inputs, Some(0.05)), Odometry));
        let update = |inputs: &mut Inputs, time, landmarks| {
            inputs
                .vio
                .observe(&visual_sample(time, landmarks), Instant::now());
            inputs.sensors.timestamp = time;
            inputs.sensors.attitude = fc_samples(time, 1.8);
            inputs.estimate.as_mut().unwrap().timestamp = time;
        };
        update(&mut inputs, 2., 12);
        inputs.sensors.impulse.x = 0.05;
        assert!(matches!(observer.observe(&inputs, Some(0.05)), Odometry));
        update(&mut inputs, 3., 1);
        inputs.sensors.impulse.x = 0.10;
        inputs.sensors.impulse.z = 0.2;
        inputs.estimate.as_mut().unwrap().velocity.y = 0.2;
        assert!(
            matches!(observer.observe(&inputs, Some(0.05)), InertialSpeed(v) if (v-0.03).abs()<1e-5)
        );
        let stopped = observer.vertical().unwrap();
        assert!(stopped.vz.abs() < 1e-5 && (stopped.z - 0.02).abs() < 1e-5);
        let mut late = visual_sample(3.2, 12);
        late.posterior_time = 3.;
        inputs.vio.observe(&late, Instant::now());
        inputs.sensors.timestamp = 3.2;
        inputs.sensors.attitude = fc_samples(3.2, 1.8);
        inputs.estimate.as_mut().unwrap().timestamp = 3.2;
        inputs.sensors.impulse.y = 0.18;
        assert!(matches!(observer.observe(&inputs, Some(0.05)), InertialSpeed(v) if v>0.17));
        update(&mut inputs, 7.01, 0);
        assert!(matches!(observer.observe(&inputs, Some(0.05)), Unavailable));
        update(&mut inputs, 7.1, 6);
        assert!(matches!(observer.observe(&inputs, Some(0.05)), Odometry));
        update(&mut inputs, 8.11, 6);
        assert!(matches!(observer.observe(&inputs, Some(0.05)), Odometry));
        update(&mut inputs, 8.2, 0);
        assert!(matches!(observer.observe(&inputs, Some(0.05)), InertialSpeed(v) if v>0.17));
        let imu = inputs.sensors.imu.take();
        assert!(matches!(observer.observe(&inputs, Some(0.05)), Unavailable));
        inputs.sensors.imu = imu;
        assert!(matches!(observer.observe(&inputs, Some(0.05)), Unavailable));
        update(&mut inputs, 8.3, 12);
        assert!(matches!(observer.observe(&inputs, Some(0.8)), Odometry));
        update(&mut inputs, 8.4, 0);
        assert!(matches!(observer.observe(&inputs, Some(0.05)), Unavailable));
    }

    #[test]
    fn contact_support_requires_fresh_gravity_force_and_low_rotation() {
        let mut inputs = sensor_inputs();
        assert!(health_of(&inputs).landing_motion_low);
        inputs.sensors.imu.as_mut().unwrap().specific_force = 0.;
        assert!(!health_of(&inputs).landing_motion_low);
        inputs.sensors.imu.as_mut().unwrap().specific_force = f64::from(firefly_flight::G);
        inputs.sensors.imu.as_mut().unwrap().rate.x = 0.3;
        assert!(!health_of(&inputs).landing_motion_low);
        inputs.sensors.imu.as_mut().unwrap().rate.x = 0.;
        inputs.sensors.imu.as_mut().unwrap().received -= IMU_STALE_LIMIT * 2;
        assert!(!health_of(&inputs).landing_motion_low);
    }

    #[test]
    fn truth_cannot_initialize_or_arm_controller() {
        let inputs = Inputs {
            plant: Some((PlantStateMessage::default(), Instant::now())),
            vehicle: Some((QuadParams::default(), Airframe::default())),
            command: Some(ReceivedCommand {
                command: Ok(Command::Arm),
                sequence: 1,
            }),
            ..Inputs::default()
        };
        let mut controller = Controller::new(FsmParams::default(), ControlParams::default());
        assert!(controller.demand(&inputs, 0.001).is_none());
        assert!(!controller.attitude_ready);
        assert_eq!(
            controller.fsm.state(),
            firefly_flight::FlightState::Disarmed
        );
    }

    #[test]
    fn changing_truth_cannot_change_demand() {
        let mut inputs = sensor_inputs();
        let mut a = Controller::new(FsmParams::default(), ControlParams::default());
        let mut b = Controller::new(FsmParams::default(), ControlParams::default());
        for _ in 0..1000 {
            a.demand(&inputs, 0.001);
            b.demand(&inputs, 0.001);
        }
        for (sequence, command) in [(1, Command::Arm), (2, Command::Takeoff { altitude: 1.0 })] {
            inputs.command = Some(ReceivedCommand {
                sequence,
                command: Ok(command),
            });
            inputs.plant = None;
            let left = a.demand(&inputs, 0.001).and_then(AngleDemand::channels);
            inputs.plant = Some((
                PlantStateMessage {
                    position_x: 1000.0,
                    velocity_z: -100.0,
                    quat_w: f64::NAN,
                    ..PlantStateMessage::default()
                },
                Instant::now(),
            ));
            let right = b.demand(&inputs, 0.001).and_then(AngleDemand::channels);
            assert_eq!(left, right);
        }
        assert_eq!(a.fsm.state(), firefly_flight::FlightState::Takeoff);
        assert!(a.demand(&inputs, 0.001).unwrap().thrust > 0.);
        inputs.estimate.as_mut().unwrap().received_at =
            Instant::now().checked_sub(Duration::from_secs(2)).unwrap();
        let fallback = a.demand(&inputs, 0.001).unwrap();
        assert!(fallback.thrust > 0. && fallback.channels().is_some());
        assert_eq!(a.fsm.state(), firefly_flight::FlightState::AttitudeFallback);
        let estimate = inputs.estimate.as_mut().unwrap();
        estimate.position = Vector3::repeat(10000.);
        estimate.velocity = Vector3::repeat(-1000.);
        let same = a.demand(&inputs, 0.001).unwrap();
        assert_eq!(fallback.channels(), same.channels());
    }
    fn airborne(inputs: &mut Inputs) -> Controller {
        let mut controller = Controller::new(FsmParams::default(), ControlParams::default());
        for (sequence, command) in [(1, Command::Arm), (2, Command::Takeoff { altitude: 1.0 })] {
            inputs.command = Some(ReceivedCommand {
                sequence,
                command: Ok(command),
            });
            controller.demand(inputs, 0.001);
        }
        inputs.estimate.as_mut().unwrap().position.z = 1.;
        controller
    }

    #[test]
    fn stale_vio_latches_fallback_on_fc_attitude_until_explicit_recovery() {
        let mut inputs = sensor_inputs();
        let mut controller = airborne(&mut inputs);
        inputs.sensors.imu.as_mut().unwrap().rate.z = 0.3;
        controller.demand(&inputs, 0.001);
        assert!((controller.attitude.angle() - 1.8).abs() < 1e-6);
        assert_eq!(controller.ang_vel.unwrap().z, 0.3);
        inputs.sensors.timestamp += 0.06;
        inputs.sensors.attitude = fc_samples(inputs.imu_time(), 1.8);
        let demand = controller.demand(&inputs, 0.001).unwrap();
        assert!(controller.attitude_ready);
        assert_eq!(
            controller.fsm.state(),
            firefly_flight::FlightState::AttitudeFallback
        );
        assert!(demand.thrust > 0.);
        assert_eq!((demand.roll, demand.pitch, demand.yaw_rate), (0., 0., 0.));
        inputs
            .vio
            .observe(&visual_sample(inputs.imu_time(), 12), Instant::now());
        controller.demand(&inputs, 0.001);
        assert_eq!(
            controller.fsm.state(),
            firefly_flight::FlightState::AttitudeFallback
        );
        inputs.command = Some(ReceivedCommand {
            command: Ok(Command::Hold),
            sequence: 3,
        });
        controller.demand(&inputs, 0.001);
        assert!(controller.attitude_ready);
        assert_eq!(controller.fsm.state(), firefly_flight::FlightState::Hold);
    }

    #[test]
    fn new_fc_session_cuts_demand_and_prevents_recovery() {
        let mut inputs = sensor_inputs();
        let mut controller = airborne(&mut inputs);
        inputs.sensors.attitude.observe(
            firefly_pubsub::attitude::FcAttitudeMessage::new(1.01, 10, 0, [0., 0., 0., 1.]),
            Instant::now(),
        );
        inputs.command = Some(ReceivedCommand {
            command: Ok(Command::Hold),
            sequence: 3,
        });
        assert!(controller.demand(&inputs, 0.001).is_none());
        assert_eq!(
            controller.fsm.state(),
            firefly_flight::FlightState::AttitudeFallback
        );
        assert!(!controller.attitude_ready);
    }

    #[test]
    fn track_reports_only_the_odom_goal_used_by_the_position_controller() {
        let mut inputs = sensor_inputs();
        let mut controller = Controller::new(FsmParams::default(), ControlParams::default());
        let mut reference = ReferenceMessage {
            timestamp: inputs.imu_time(),
            goal_timestamp: 42.,
            has_alignment: 1,
            ..Default::default()
        };
        inputs.reference = Some((reference, Instant::now()));
        inputs.command = Some(ReceivedCommand {
            command: Ok(Command::Arm),
            sequence: 1,
        });
        controller.demand(&inputs, 0.001);
        assert_eq!(controller.tracked_odom_goal, None);
        inputs.command = Some(ReceivedCommand {
            command: Ok(Command::Track),
            sequence: 2,
        });
        assert!(
            controller
                .demand(&inputs, 0.001)
                .and_then(AngleDemand::channels)
                .is_some()
        );
        assert_eq!(controller.tracked_odom_goal, Some(42.));

        inputs.reference = None;
        controller.demand(&inputs, 0.001);
        assert_eq!(controller.fsm.state(), firefly_flight::FlightState::Track);
        assert_eq!(controller.tracked_odom_goal, None);
        reference.alignment_rotation = [0.; 4];
        inputs.reference = Some((reference, Instant::now()));
        controller.demand(&inputs, 0.001);
        assert_eq!(controller.tracked_odom_goal, None);
        reference.alignment_rotation[3] = 1.;
        reference.timestamp -= 0.4;
        inputs.sensors.count = 1;
        inputs.reference = Some((reference, Instant::now()));
        controller.demand(&inputs, 0.001);
        assert_eq!(controller.tracked_odom_goal, None);
        reference.timestamp = inputs.imu_time();
        reference.goal_timestamp = 41.;
        inputs.reference = Some((reference, Instant::now()));
        controller.demand(&inputs, 0.001);
        assert_eq!(controller.tracked_odom_goal, Some(41.));
    }

    #[test]
    fn grounded_vio_datum_changes_only_with_the_estimator_session() {
        let mut inputs = sensor_inputs();
        let mut pilot = Controller::new(FsmParams::default(), ControlParams::default());
        pilot.demand(&inputs, 0.02);
        let first = pilot.fsm.origin_z().unwrap();
        inputs.estimate.as_mut().unwrap().position.z += 0.2;
        pilot.demand(&inputs, 0.02);
        assert_eq!(pilot.fsm.origin_z(), Some(first));
        let mut next_session = visual_sample(inputs.imu_time(), 12);
        next_session.session += 1;
        inputs.vio = frames::VioPosition::default();
        inputs.vio.observe(&next_session, Instant::now());
        pilot.demand(&inputs, 0.02);
        assert!((pilot.fsm.origin_z().unwrap() - first - 0.2).abs() < 1e-5);
    }

    #[test]
    fn pad_contact_plane_corrects_vertical_odometry_drift_at_handover() {
        let mut inputs = sensor_inputs();
        let mut pilot = Controller::new(FsmParams::default(), ControlParams::default());
        let mut state = QuadState::default();
        pilot
            .fsm
            .command(Command::Arm, health_of(&inputs), &state)
            .unwrap();

        let mut odom = inputs.estimate.unwrap();
        odom.position.z = 2.05;
        let mut pad = odom;
        pad.position.z = 1.9;
        for (dt, z) in [(-0.01, 2.054), (0.01, 2.046), (0.09, 2.014)] {
            inputs.frames.observe_odom(
                &OdomMessage {
                    timestamp: pad.timestamp + dt,
                    position_z: z,
                    is_initialized: true,
                    ..Default::default()
                },
                Instant::now(),
            );
        }
        odom.timestamp += 0.09;
        odom.position.z = 2.014;
        inputs.estimate = Some(odom);
        inputs.pad_estimate = Some(pad);
        inputs.pad_in_control = true;
        state.position.z = pad.position.z;
        pilot.update_feedback_frame(&inputs, &state);
        assert_eq!(pilot.fsm.origin_z(), Some(0.));

        // Stale H and current odometry cannot define a new ground plane on release.
        inputs.pad_in_control = false;
        odom.timestamp += 1.;
        odom.position.z = 0.35;
        inputs.estimate = Some(odom);
        state.position.z = odom.position.z;
        pilot.update_feedback_frame(&inputs, &state);
        assert!((pilot.fsm.altitude_above_origin(&state) - 0.20).abs() < 1e-5);
    }

    #[test]
    fn pad_arming_uses_fc_and_imu_without_vio() {
        let mut inputs = sensor_inputs();
        inputs.vio = frames::VioPosition::SessionChanged;
        inputs.pad_requested = true;
        inputs.pad_in_control = true;
        let mut controller = Controller::new(FsmParams::default(), ControlParams::default());
        let estimate = inputs.estimate.take();
        inputs.level_from_fc = None;
        let health = health_of(&inputs);
        assert!(health.estimator_ready && health.attitude_session_ok);
        assert_eq!(
            controller.fsm.arming_check(health, &QuadState::default()),
            Err(ArmingCheck::OdometryAlive)
        );
        inputs.pad_estimate = estimate;
        inputs.pad_reference = Some((
            ReferenceMessage {
                timestamp: inputs.imu_time(),
                position_z: 0.2,
                has_alignment: 1,
                ..Default::default()
            },
            Instant::now(),
        ));
        inputs.command = Some(ReceivedCommand {
            command: Ok(Command::Arm),
            sequence: 1,
        });
        controller.demand(&inputs, 0.001);
        assert_eq!(
            controller.fsm.state(),
            firefly_flight::FlightState::ArmedGrounded
        );
        inputs.command = Some(ReceivedCommand {
            command: Ok(Command::Track),
            sequence: 2,
        });
        controller.demand(&inputs, 0.001);
        assert_eq!(controller.fsm.state(), firefly_flight::FlightState::Track);
    }

    #[test]
    fn arm_requires_fresh_fc_attitude_even_with_valid_vio() {
        let mut inputs = sensor_inputs();
        inputs.sensors.attitude = fc_attitude::FcAttitude::default();
        inputs.command = Some(ReceivedCommand {
            command: Ok(Command::Arm),
            sequence: 1,
        });
        let mut controller = Controller::new(FsmParams::default(), ControlParams::default());
        assert!(controller.demand(&inputs, 0.001).is_none());
        assert_eq!(controller.arming_failed, ArmingCheck::EstimatorReady.bit());
        assert_eq!(
            controller.fsm.state(),
            firefly_flight::FlightState::Disarmed
        );
    }
}
