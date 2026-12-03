use std::{
    collections::VecDeque,
    time::{Duration, Instant, SystemTime, UNIX_EPOCH},
};

use firefly_error::Result;
use firefly_pubsub::{
    activity::{ACTIVITY_TOPIC, ActivityMessage, LANDING, MAX_OWNERS},
    attitude::{ATTITUDE_TOPIC, AttitudeMessage},
    camera::{
        CAMERA_DOWN_TOPIC, DEPTH_TOPIC, DOWN_HEIGHT, DOWN_SENSOR_ID, DOWN_WIDTH, DepthImageMessage,
        DownImageMessage, IMAGE_HEIGHT, IMAGE_WIDTH,
    },
    command::CommandMessage,
    fc_status::{FC_STATUS_BUFFER_SIZE, FC_STATUS_TOPIC, FcStatusMessage},
    goal::GoalMessage,
    landing::{
        LANDING_COMMAND_TOPIC, LANDING_STATUS_TOPIC, LandingCommand, LandingCommandMessage,
        LandingStatusMessage, PAD_ALIGNMENT_TOPIC, PAD_ODOMETRY_TOPIC, PAD_REFERENCE_TOPIC,
        PadAlignmentMessage,
    },
    node::{IpcNode, create_node},
    odom::{ODOM_TOPIC, OdomMessage},
    plant::{AIRFRAME_BUFFER_SIZE, AIRFRAME_TOPIC, AirframeMessage},
    publish::Publisher,
    reference::{REFERENCE_TOPIC, ReferenceMessage},
    request::MissionRequest,
    subscriber::{Subscriber, SubscriberOptions},
    trajectory::{
        PLANNER_HEARTBEAT_TOPIC, PLANNER_STATUS_TOPIC, PlannerHeartbeatMessage,
        PlannerStatusMessage,
    },
};
use iceoryx2::prelude::ZeroCopySend;

pub fn nanos() -> u64 {
    SystemTime::now()
        .duration_since(UNIX_EPOCH)
        .unwrap_or_default()
        .as_nanos() as u64
}

pub struct Input<T: std::fmt::Debug + ZeroCopySend + 'static> {
    port: Subscriber<T>,
    sample: Option<(T, Instant)>,
}

impl<T: Copy + std::fmt::Debug + ZeroCopySend + 'static> Input<T> {
    fn new(port: Subscriber<T>) -> Self {
        Self { port, sample: None }
    }
    fn pump(&mut self, stamp: impl Fn(T) -> f64) -> Result<()> {
        while let Some(value) = self.port.receive()? {
            if self
                .sample
                .is_none_or(|(old, _)| stamp(*value) != stamp(old))
            {
                self.sample = Some((*value, Instant::now()));
            }
        }
        Ok(())
    }
    pub fn fresh(&self) -> Option<T> {
        self.within(Duration::from_secs(1))
    }
    pub fn within(&self, age: Duration) -> Option<T> {
        self.sample
            .filter(|(_, t)| t.elapsed() < age)
            .map(|(v, _)| v)
    }
}

const DEPTH_MIN_FRAMES: usize = 10;
const DEPTH_MAX_GAP_S: f64 = 0.25;
const DEPTH_MAX_AGE_S: f64 = 0.5;

/// 15 Hz 标称输出下，记录格式正确的新帧在最近一秒的时间戳。
#[derive(Default)]
pub struct DepthHealth {
    last_stamp: Option<f64>,
    valid_since: Option<f64>,
    window: VecDeque<f64>,
    received: Option<Instant>,
}

impl DepthHealth {
    pub fn reset_streak(&mut self) {
        self.valid_since = None;
        self.window.clear();
        self.received = None;
    }

    pub fn ready(&self, clock: f64) -> bool {
        self.received
            .is_some_and(|at| at.elapsed().as_secs_f64() <= DEPTH_MAX_GAP_S)
            && self.window.back().is_some_and(|&stamp| {
                Self::fresh_stamp(stamp, clock)
                    && self.valid_since.is_some_and(|since| stamp - since >= 1.)
            })
            && self.window.len() >= DEPTH_MIN_FRAMES
    }

    fn fresh_stamp(stamp: f64, clock: f64) -> bool {
        (-0.1..=DEPTH_MAX_AGE_S).contains(&(clock - stamp))
    }

    fn observe(&mut self, sample: &DepthImageMessage, clock: f64) {
        let stamp = sample.timestamp;
        if !Self::fresh_stamp(stamp, clock) || self.last_stamp.is_some_and(|old| stamp <= old) {
            return;
        }
        self.last_stamp = Some(stamp);
        if sample.width as usize != IMAGE_WIDTH || sample.height as usize != IMAGE_HEIGHT {
            self.reset_streak();
            return;
        }
        if self
            .window
            .back()
            .is_some_and(|&old| stamp - old > DEPTH_MAX_GAP_S)
            || self
                .received
                .is_some_and(|at| at.elapsed().as_secs_f64() > DEPTH_MAX_GAP_S)
        {
            self.reset_streak();
        }
        self.received = Some(Instant::now());
        self.valid_since.get_or_insert(stamp);
        self.window.push_back(stamp);
        while self.window.front().is_some_and(|&old| stamp - old > 1.) {
            self.window.pop_front();
        }
    }
}

pub struct Bus {
    pub supervisor: crate::supervisor::Supervisor,
    pub airframe: Input<AirframeMessage>,
    pub heartbeat: Input<PlannerHeartbeatMessage>,
    pub log: firefly_observability::LogIpc,
    pub odom: Input<OdomMessage>,
    odom_history: VecDeque<OdomMessage>,
    pub attitude: Input<AttitudeMessage>,
    pub fc: Input<FcStatusMessage>,
    pub landing: Input<LandingStatusMessage>,
    down_camera: Subscriber<DownImageMessage>,
    down_frame: Option<(f64, Instant)>,
    pub planner: Input<PlannerStatusMessage>,
    pub reference: Input<ReferenceMessage>,
    pub pad_reference: Input<ReferenceMessage>,
    pub pad_odom: Input<OdomMessage>,
    pub depth_health: DepthHealth,
    depth: Subscriber<DepthImageMessage>,
    command: Publisher<CommandMessage>,
    pub goal: Publisher<GoalMessage>,
    landing_command: Publisher<LandingCommandMessage>,
    pad_alignment: Publisher<PadAlignmentMessage>,
    activity: Publisher<ActivityMessage>,
    lease_owner: u64,
    lease_sent: Option<Instant>,
}
impl Input<OdomMessage> {
    pub fn last_stamp(&self) -> f64 {
        self.sample.map_or(-1., |(sample, _)| sample.timestamp)
    }
}
impl Bus {
    pub fn open() -> Result<Self> {
        let node = create_node()?;
        Self::open_on(&node)
    }

    pub(crate) fn open_on(node: &IpcNode) -> Result<Self> {
        Ok(Self {
            supervisor: crate::supervisor::Supervisor::spawn(),
            airframe: Input::new(Subscriber::with_topic_and_buffer(
                node,
                AIRFRAME_TOPIC,
                AIRFRAME_BUFFER_SIZE,
            )?),
            heartbeat: Input::new(Subscriber::with_topic(node, PLANNER_HEARTBEAT_TOPIC)?),
            log: firefly_observability::init_ipc(node, "flight"),
            odom: Input::new(Subscriber::with_topic_and_buffer(node, ODOM_TOPIC, 2)?),
            odom_history: VecDeque::new(),
            attitude: Input::new(Subscriber::with_topic_and_buffer(node, ATTITUDE_TOPIC, 2)?),
            fc: Input::new(Subscriber::with_options(
                node,
                FC_STATUS_TOPIC,
                SubscriberOptions {
                    buffer_size: 1,
                    service_max_buffer_size: Some(FC_STATUS_BUFFER_SIZE),
                    max_publishers: Some(1),
                },
            )?),
            down_camera: Subscriber::with_topic(node, CAMERA_DOWN_TOPIC)?,
            down_frame: None,
            landing: Input::new(Subscriber::with_topic_and_buffer(
                node,
                LANDING_STATUS_TOPIC,
                2,
            )?),
            planner: Input::new(Subscriber::with_topic_and_buffer(
                node,
                PLANNER_STATUS_TOPIC,
                2,
            )?),
            reference: Input::new(Subscriber::with_topic_and_buffer(node, REFERENCE_TOPIC, 2)?),
            pad_reference: Input::new(Subscriber::with_topic(node, PAD_REFERENCE_TOPIC)?),
            pad_odom: Input::new(Subscriber::with_topic(node, PAD_ODOMETRY_TOPIC)?),
            depth_health: DepthHealth::default(),
            depth: Subscriber::with_topic_and_buffer(node, DEPTH_TOPIC, 1)?,
            command: CommandMessage::publisher(node)?,
            goal: GoalMessage::publisher(node)?,
            landing_command: Publisher::with_topic(node, LANDING_COMMAND_TOPIC)?,
            pad_alignment: Publisher::with_topic(node, PAD_ALIGNMENT_TOPIC)?,
            activity: Publisher::with_topic_buffer_publishers(
                node,
                ACTIVITY_TOPIC,
                Some(8),
                Some(MAX_OWNERS),
            )?,
            lease_owner: nanos(),
            lease_sent: None,
        })
    }
    pub fn pump(&mut self) -> Result<()> {
        self.airframe.pump(|v| v.timestamp)?;
        self.heartbeat.pump(|v| v.sequence as f64)?;
        self.fc.pump(|v| v.timestamp)?;
        let session = self.attitude.fresh().map(|a| a.session);
        self.attitude.pump(|v| v.timestamp)?;
        if self.attitude.fresh().map(|a| a.session) != session {
            self.odom_history.clear();
        }
        while let Some(sample) = self.odom.port.receive()? {
            let stamp = sample.timestamp;
            if !sample.is_initialized
                || self
                    .odom_history
                    .back()
                    .is_some_and(|old| old.timestamp > stamp)
            {
                self.odom_history.clear();
            }
            if self.odom.sample.is_some_and(|(old, _)| {
                old.timestamp == stamp && old.is_initialized == sample.is_initialized
            }) {
                continue;
            }
            self.odom.sample = Some((*sample, Instant::now()));
            if sample.is_initialized && stamp.is_finite() {
                while self
                    .odom_history
                    .front()
                    .is_some_and(|old| stamp - old.timestamp > 0.5)
                {
                    self.odom_history.pop_front();
                }
                self.odom_history.push_back(*sample);
            }
        }
        self.planner.pump(|v| v.timestamp)?;
        self.reference.pump(|v| v.timestamp)?;
        self.pad_reference.pump(|v| v.timestamp)?;
        self.pad_odom.pump(|v| v.timestamp)?;
        while let Some(frame) = self.down_camera.receive()? {
            if frame.sensor_id == DOWN_SENSOR_ID
                && frame.width as usize == DOWN_WIDTH
                && frame.height as usize == DOWN_HEIGHT
                && frame.timestamp.is_finite()
                && frame.timestamp >= 0.
                && self.down_frame.is_none_or(|(old, _)| frame.timestamp > old)
            {
                self.down_frame = Some((frame.timestamp, Instant::now()));
            }
        }
        self.landing.pump(|v| v.timestamp)?;
        while let Some(sample) = self.depth.receive()? {
            if let Some(fc) = self.fc.within(Duration::from_millis(250)) {
                self.depth_health.observe(&sample, fc.timestamp);
            }
        }
        Ok(())
    }
    pub fn down_camera_ready(&self, clock: f64) -> bool {
        let age = Duration::from_millis(150);
        self.down_frame.is_some_and(|(stamp, received)| {
            received.elapsed() <= age && (clock - stamp).abs() <= age.as_secs_f64()
        })
    }

    pub fn paired_pad_odometry(&self, window: Duration) -> Option<(OdomMessage, OdomMessage)> {
        let pad = self.pad_odom.within(window)?;
        let latest = self.odom.within(window)?;
        if !latest.is_initialized
            || !pad.is_initialized
            || (latest.timestamp - pad.timestamp).abs() > window.as_secs_f64()
        {
            return None;
        }
        let distance = |odom: &OdomMessage| (odom.timestamp - pad.timestamp).abs();
        let odom = self
            .odom_history
            .iter()
            .min_by(|a, b| distance(a).total_cmp(&distance(b)))?;
        (distance(odom) <= 0.05).then_some((*odom, pad))
    }
    pub fn navigation(&self) -> Option<(OdomMessage, u64, firefly_flight::FlightState)> {
        let pose = self.odom.fresh()?;
        let attitude = self.attitude.fresh()?;
        let fc = self.fc.fresh()?;
        firefly_odometry::Snapshot::from_message(&pose)?;
        (attitude.session != 0
            && (attitude.timestamp - pose.timestamp).abs() < 0.5
            && (fc.timestamp - pose.timestamp).abs() < 0.5)
            .then_some((
                pose,
                attitude.session,
                firefly_flight::FlightState::from_code(fc.mode)?,
            ))
    }
    pub fn command(&self, kind: u8, altitude: f64, sequence: u64) -> Result<()> {
        self.command
            .publish(CommandMessage {
                kind,
                altitude,
                sequence,
                timestamp: sequence as f64 / 1e9,
            })
            .map(|_| ())
    }
    /// pad 阶段指令：唯一入口，不带序号，重复投递由 landing 按时间戳去重。
    pub fn landing_command(&self, command: LandingCommand, timestamp: f64) -> Result<()> {
        self.landing_command
            .publish(command.encode(timestamp))
            .map(|_| ())
    }
    /// 交接 A：把 `pad ← odom` 原子发布给场地固定层消费者。
    pub fn alignment(&self, message: PadAlignmentMessage) -> Result<()> {
        self.pad_alignment.publish(message).map(|_| ())
    }
    pub fn landing_active(&self) -> bool {
        self.lease_sent.is_some()
    }
    pub fn lease(&mut self, enabled: bool) -> Result<()> {
        if enabled
            && self
                .lease_sent
                .is_none_or(|t| t.elapsed() >= Duration::from_millis(200))
            || !enabled && self.lease_sent.is_some()
        {
            if !enabled {
                self.landing_command(LandingCommand::Release, nanos() as f64 / 1e9)?;
            }
            self.activity.publish(ActivityMessage {
                timestamp: self.fc.fresh().map_or(0., |f| f.timestamp),
                owner: self.lease_owner,
                sequence: nanos(),
                mask: if enabled { LANDING } else { 0 },
                lease_ms: if enabled { 1000 } else { 0 },
            })?;
            self.lease_sent = enabled.then(Instant::now);
        }
        Ok(())
    }
}

pub fn speed(p: OdomMessage) -> f64 {
    p.velocity_x.hypot(p.velocity_y).hypot(p.velocity_z)
}

#[cfg(test)]
mod tests {
    use super::*;

    fn depth_frame() -> Box<DepthImageMessage> {
        let mut frame = Box::new(DepthImageMessage::default());
        frame.width = u32::try_from(IMAGE_WIDTH).unwrap();
        frame.height = u32::try_from(IMAGE_HEIGHT).unwrap();
        frame
    }

    #[test]
    fn depth_readiness_requires_fresh_new_frames_and_a_full_window() {
        let mut health = DepthHealth::default();
        let mut frame = depth_frame();
        for i in 0..10 {
            frame.timestamp = 10. + f64::from(i) / 10.;
            health.observe(&frame, frame.timestamp);
            health.observe(&frame, frame.timestamp);
        }
        assert_eq!(health.window.len(), 10);
        assert!(!health.ready(10.9));
        frame.timestamp = 11.;
        health.observe(&frame, 11.);
        assert!(health.ready(11.));
        assert!(!health.ready(11.51));

        health.reset_streak();
        health.observe(&frame, 11.);
        assert!(health.window.is_empty());
        frame.timestamp = 11.1;
        health.observe(&frame, 12.);
        assert!(health.window.is_empty());
        frame.timestamp = 12.;
        health.observe(&frame, 12.);
        frame.timestamp = 12.4;
        health.observe(&frame, 12.4);
        assert_eq!(health.window.len(), 1);
        frame.timestamp = 12.5;
        frame.width -= 1;
        health.observe(&frame, 12.5);
        assert!(health.window.is_empty());
    }

    #[test]
    fn depth_readiness_is_independent_of_pixel_values() {
        let mut health = DepthHealth::default();
        let mut frame = depth_frame();
        for i in 0..=10 {
            frame.timestamp = 20. + f64::from(i) / 10.;
            health.observe(&frame, frame.timestamp);
        }
        assert!(health.ready(21.));
        for (i, value) in [2.9, 7., f32::NAN, 0.].into_iter().enumerate() {
            frame.timestamp = 21.1 + f64::from(u32::try_from(i).unwrap()) / 10.;
            frame.data.fill(value);
            health.observe(&frame, frame.timestamp);
            assert_eq!(health.window.back(), Some(&frame.timestamp));
            assert!(health.ready(frame.timestamp));
        }
    }
}
