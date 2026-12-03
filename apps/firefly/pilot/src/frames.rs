//! 飞控反馈固定在 odom 系；同时间戳的地图位姿仅用于建立 map←odom 边。
use firefly_base::{FrameId, RigidTransform};
use firefly_flight::PositionSetpoint;
use firefly_pubsub::attitude::AttitudeMessage;
use firefly_pubsub::odom::OdomMessage;
use firefly_pubsub::reference::ReferenceMessage;
use nalgebra::{Point3, UnitQuaternion, Vector3};
use std::collections::VecDeque;
use std::time::{Duration, Instant};

#[derive(Default)]
pub struct ControlFrames {
    history: VecDeque<(f64, RigidTransform, Instant, bool)>,
    corrected: Option<(OdomMessage, Instant)>,
    alignment: Alignment,
}

#[derive(Default)]
enum Alignment {
    #[default]
    Waiting,
    Valid {
        odom_from_map: RigidTransform,
        time: f64,
        received: Instant,
    },
    Invalid {
        time: f64,
    },
}

impl Alignment {
    fn time(&self) -> Option<f64> {
        match *self {
            Self::Waiting => None,
            Self::Valid { time, .. } | Self::Invalid { time } => Some(time),
        }
    }
    fn current(&self) -> Option<(RigidTransform, Instant)> {
        match *self {
            Self::Valid {
                odom_from_map,
                received,
                ..
            } => Some((odom_from_map, received)),
            Self::Waiting | Self::Invalid { .. } => None,
        }
    }
    fn invalidate(&mut self) {
        if let Some(time) = self.time() {
            *self = Self::Invalid { time };
        }
    }
}
impl ControlFrames {
    pub fn level_from_fc(
        &self,
        attitude: super::fc_attitude::Attitude,
    ) -> Option<UnitQuaternion<f32>> {
        let (time, pose, ..) = self.history.back()?;
        if (*time - attitude.timestamp).abs() > super::IMU_STALE_LIMIT.as_secs_f64() {
            return None;
        }
        let yaw = firefly_flight::yaw_of;
        let offset = yaw(pose.isometry().rotation.cast()) - yaw(attitude.rotation);
        Some(UnitQuaternion::from_axis_angle(&Vector3::z_axis(), offset))
    }

    pub fn observe_odom(&mut self, msg: &OdomMessage, now: Instant) -> bool {
        if !valid(msg)
            || self
                .history
                .back()
                .is_some_and(|(time, ..)| msg.timestamp <= *time)
        {
            return false;
        }
        let Ok(pose) = msg.body_pose(FrameId::ODOM) else {
            return false;
        };
        self.history
            .push_back((msg.timestamp, pose, now, msg.is_initialized));
        while self.history.len() > 256
            || self
                .history
                .front()
                .is_some_and(|(t, ..)| msg.timestamp - *t > 2.0)
        {
            self.history.pop_front();
        }
        self.update_alignment();
        true
    }

    /// Interpolate initialized odometry around a pad camera exposure.
    pub fn height_at(&self, stamp: f64) -> Option<f32> {
        let next = self.history.partition_point(|(time, ..)| *time < stamp);
        let (end, end_pose, _, true) = self.history.get(next)? else {
            return None;
        };
        let z = end_pose.isometry().translation.z;
        if *end == stamp {
            return Some(z as f32);
        }
        let (start, start_pose, _, true) = self.history.get(next.checked_sub(1)?)? else {
            return None;
        };
        if end - start > 0.05 {
            return None;
        }
        let fraction = (stamp - start) / (end - start);
        let start_z = start_pose.isometry().translation.z;
        Some(((z - start_z).mul_add(fraction, start_z)) as f32)
    }
    pub fn observe_corrected(&mut self, msg: OdomMessage, now: Instant) {
        if !valid(&msg) || !msg.is_initialized || msg.body_pose(FrameId::MAP).is_err() {
            self.alignment.invalidate();
            return;
        }
        if self
            .corrected
            .as_ref()
            .is_none_or(|(old, _)| msg.timestamp > old.timestamp)
        {
            self.corrected = Some((msg, now));
            self.update_alignment();
        }
    }
    fn update_alignment(&mut self) {
        let Some((msg, received)) = self.corrected else {
            return;
        };
        if self
            .alignment
            .time()
            .is_some_and(|time| msg.timestamp <= time)
        {
            return;
        }
        let Some((_, raw, raw_received, _)) = self
            .history
            .iter()
            .find(|(t, ..)| (*t - msg.timestamp).abs() < 1e-9)
        else {
            return;
        };
        let Ok(map_body) = msg.body_pose(FrameId::MAP) else {
            return;
        };
        let Ok(map_odom) = map_body.compose(&raw.inverse()) else {
            return;
        };
        self.alignment = Alignment::Valid {
            odom_from_map: map_odom.inverse(),
            received: received.min(*raw_received),
            time: msg.timestamp,
        };
    }
    /// `dt` 为参考到 IMU 时刻的传感器时间差（秒），用于外推参考；调用方负责限幅。
    pub fn reference(
        &self,
        msg: &ReferenceMessage,
        now: Instant,
        max_age: Duration,
        dt: f64,
    ) -> Option<PositionSetpoint> {
        let transform = match msg.has_alignment {
            1 => {
                // 参考自带的参考系←odom 快照不依赖里程计；仅当本地已有 odom 时
                // 才用它的到达时刻做新鲜度判定，供 pad 阶段在无 VIO 时使用。
                if let Some((_, _, received, _)) = self.history.back()
                    && now.duration_since(*received) > max_age
                {
                    return None;
                }
                RigidTransform::from_parts(
                    FrameId::MAP,
                    FrameId::ODOM,
                    msg.alignment_translation,
                    msg.alignment_rotation,
                )
                .ok()?
                .inverse()
            }
            0 => {
                let (odom_from_map, received) = self.alignment.current()?;
                if now.duration_since(received) > max_age {
                    return None;
                }
                odom_from_map
            }
            _ => return None,
        };
        let position = transform.point(Point3::new(msg.position_x, msg.position_y, msg.position_z));
        let velocity =
            transform.vector(Vector3::new(msg.velocity_x, msg.velocity_y, msg.velocity_z));
        let acceleration = transform.vector(Vector3::new(
            msg.acceleration_x,
            msg.acceleration_y,
            msg.acceleration_z,
        ));
        // 设定点外推到当前时刻：p += v·dt + ½a·dt²，v += a·dt（刚体变换下与先
        // 变换后外推等价）。
        let position = position + velocity * dt + 0.5 * acceleration * dt * dt;
        let velocity = velocity + acceleration * dt;
        let direction = transform.vector(Vector3::new(msg.yaw.cos(), msg.yaw.sin(), 0.));
        let derivative =
            transform.vector(Vector3::new(-msg.yaw.sin(), msg.yaw.cos(), 0.)) * msg.yaw_dot;
        let horizontal = direction.x * direction.x + direction.y * direction.y;
        if horizontal < 1e-12 {
            return None;
        }
        let result = PositionSetpoint {
            position: position.coords.cast::<f32>(),
            velocity: velocity.cast::<f32>(),
            acceleration: acceleration.cast::<f32>(),
            yaw: direction.y.atan2(direction.x) as f32,
            yaw_rate: ((direction.x * derivative.y - direction.y * derivative.x) / horizontal)
                as f32,
        };
        (result.position.iter().all(|v| v.is_finite())
            && result.velocity.iter().all(|v| v.is_finite())
            && result.yaw.is_finite()
            && result.yaw_rate.is_finite())
        .then_some(result)
    }
}

#[derive(Clone, Copy)]
pub struct VioSample {
    pub session: u64,
    pub timestamp: f64,
    pub posterior_time: f64,
    pub stereo_landmarks: u32,
    received: Instant,
    posterior_received: Instant,
}

#[derive(Default)]
pub enum VioPosition {
    #[default]
    Waiting,
    Tracking(VioSample),
    Invalid(VioSample),
    SessionChanged,
}

impl VioPosition {
    pub fn ages(&self, imu_time: f64) -> Option<[f64; 4]> {
        let (Self::Tracking(sample) | Self::Invalid(sample)) = *self else {
            return None;
        };
        Some([
            imu_time - sample.timestamp,
            imu_time - sample.posterior_time,
            sample.received.elapsed().as_secs_f64(),
            sample.posterior_received.elapsed().as_secs_f64(),
        ])
    }
    pub fn session_changed(&self, session: u64) -> bool {
        session != 0
            && match *self {
                Self::Waiting => false,
                Self::Tracking(last) | Self::Invalid(last) => last.session != session,
                Self::SessionChanged => true,
            }
    }

    /// Returns true when the first VIO sample establishes a new feedback frame.
    pub fn observe(&mut self, msg: &AttitudeMessage, now: Instant) -> bool {
        let last = match *self {
            Self::Waiting => None,
            Self::Tracking(last) | Self::Invalid(last) => Some(last),
            Self::SessionChanged => return false,
        };
        if msg.session == 0 {
            return false;
        }
        if let Some(last) = last {
            if msg.session != last.session {
                *self = Self::SessionChanged;
                log::error!("VIO 位置会话改变，禁止恢复位置控制");
                return false;
            }
            if msg.timestamp <= last.timestamp {
                return false;
            }
        }
        if !msg.timestamp.is_finite()
            || !msg.posterior_time.is_finite()
            || msg.posterior_time < 0.
            || msg.posterior_time > msg.timestamp
            || last.is_some_and(|s| msg.posterior_time < s.posterior_time)
            || !msg
                .angular_velocity
                .iter()
                .chain(&msg.gyro_bias)
                .all(|v| (*v as f32).is_finite())
            || RigidTransform::from_parts(FrameId::ODOM, FrameId::BODY, [0.; 3], msg.quat_xyzw)
                .is_err()
        {
            if let Some(last) = last {
                *self = Self::Invalid(last);
            }
            return false;
        }
        *self = Self::Tracking(VioSample {
            session: msg.session,
            timestamp: msg.timestamp,
            posterior_time: msg.posterior_time,
            stereo_landmarks: msg.stereo_landmarks,
            received: now,
            posterior_received: last
                .filter(|s| s.posterior_time == msg.posterior_time)
                .map_or(now, |s| s.posterior_received),
        });
        last.is_none()
    }

    pub fn fresh(&self, imu_time: f64) -> Option<VioSample> {
        use super::{IMU_STALE_LIMIT, ODOM_STALE_LIMIT};
        let Self::Tracking(sample) = *self else {
            return None;
        };
        (sample.received.elapsed() <= IMU_STALE_LIMIT
            && sample.posterior_received.elapsed() <= ODOM_STALE_LIMIT
            && (imu_time - sample.timestamp).abs() <= IMU_STALE_LIMIT.as_secs_f64()
            && imu_time - sample.posterior_time <= ODOM_STALE_LIMIT.as_secs_f64())
        .then_some(sample)
    }

    pub fn fresh_or_waiting(&self, imu_time: f64) -> bool {
        matches!(self, Self::Waiting) || self.fresh(imu_time).is_some()
    }
}
fn valid(msg: &OdomMessage) -> bool {
    msg.timestamp >= 0.
        && [
            msg.timestamp,
            msg.velocity_x,
            msg.velocity_y,
            msg.velocity_z,
        ]
        .iter()
        .all(|v| v.is_finite())
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn pad_exposure_requires_an_initialized_bracket_without_a_gap() {
        let mut frames = ControlFrames::default();
        for (time, initialized) in [(1.0, true), (1.02, false), (1.04, true), (1.14, true)] {
            frames.observe_odom(
                &OdomMessage {
                    timestamp: time,
                    position_z: time,
                    is_initialized: initialized,
                    ..Default::default()
                },
                Instant::now(),
            );
        }
        assert_eq!(frames.height_at(1.04), Some(1.04));
        for stamp in [0.99, 1.01, 1.02, 1.03, 1.09, 1.15] {
            assert!(frames.height_at(stamp).is_none());
        }
    }

    #[test]
    fn vio_prediction_cannot_hide_a_stale_posterior_or_restarted_session() {
        let mut input = VioPosition::default();
        let now = Instant::now();
        let mut msg = AttitudeMessage {
            timestamp: 1.,
            posterior_time: 1.,
            session: 7,
            quat_xyzw: [0., 0., 0., 1.],
            angular_velocity: [0.; 3],
            gyro_bias: [0.; 3],
            stereo_landmarks: 12,
        };
        let old = now.checked_sub(super::super::ODOM_STALE_LIMIT * 2).unwrap();
        assert!(input.observe(&msg, old));
        msg.timestamp = 1.01;
        input.observe(&msg, now);
        assert!(!input.fresh_or_waiting(msg.timestamp));
        msg.timestamp = 1.02;
        msg.posterior_time = msg.timestamp;
        input.observe(&msg, now);
        assert!(input.fresh_or_waiting(msg.timestamp));
        msg.timestamp = 1.03;
        msg.session += 1;
        input.observe(&msg, now);
        assert!(!input.fresh_or_waiting(msg.timestamp));
    }

    fn raw(t: f64) -> OdomMessage {
        OdomMessage {
            timestamp: t,
            is_initialized: true,
            ..Default::default()
        }
    }
    #[test]
    fn map_reference_is_converted_without_switching_feedback() {
        let now = Instant::now();
        let mut frames = ControlFrames::default();
        let raw = raw(1.);
        let q = std::f64::consts::FRAC_PI_4;
        frames.observe_odom(&raw, now);
        frames.observe_corrected(
            OdomMessage {
                position_x: 10.,
                quat_z: q.sin(),
                quat_w: q.cos(),
                ..raw
            },
            now,
        );
        let reference = ReferenceMessage {
            position_x: 10.,
            position_y: 2.,
            velocity_y: 1.,
            yaw: std::f64::consts::FRAC_PI_2,
            yaw_dot: 0.3,
            ..Default::default()
        };
        let r = frames
            .reference(&reference, now, Duration::from_millis(500), 0.0)
            .unwrap();
        assert!((r.position - Vector3::new(2., 0., 0.)).norm() < 1e-6);
        assert!((r.velocity - Vector3::x()).norm() < 1e-6);
        assert!(r.yaw.abs() < 1e-6 && (r.yaw_rate - 0.3).abs() < 1e-6);
        assert!(
            frames
                .reference(
                    &reference,
                    now + Duration::from_secs(1),
                    Duration::from_millis(500),
                    0.0
                )
                .is_none()
        );
    }
    #[test]
    fn delayed_reference_keeps_its_own_alignment_after_loop_correction() {
        let now = Instant::now();
        let mut frames = ControlFrames::default();
        frames.observe_odom(&raw(1.), now);
        frames.observe_corrected(
            OdomMessage {
                position_x: 20.,
                ..raw(1.)
            },
            now,
        );
        let reference = ReferenceMessage {
            position_x: 10.,
            position_y: 2.,
            velocity_y: 1.,
            acceleration_y: 0.5,
            yaw: std::f64::consts::FRAC_PI_2,
            yaw_dot: 0.3,
            has_alignment: 1,
            alignment_translation: [10., 0., 0.],
            alignment_rotation: [
                0.,
                0.,
                std::f64::consts::FRAC_1_SQRT_2,
                std::f64::consts::FRAC_1_SQRT_2,
            ],
            ..Default::default()
        };
        let r = frames
            .reference(&reference, now, Duration::from_millis(500), 0.)
            .unwrap();
        assert!((r.position - Vector3::new(2., 0., 0.)).norm() < 1e-6);
        assert!((r.velocity - Vector3::x()).norm() < 1e-6);
        assert!((r.acceleration - Vector3::x() * 0.5).norm() < 1e-6);
        assert!(r.yaw.abs() < 1e-6 && (r.yaw_rate - 0.3).abs() < 1e-6);
        assert!(
            frames
                .reference(
                    &reference,
                    now + Duration::from_secs(1),
                    Duration::from_millis(500),
                    0.
                )
                .is_none()
        );
    }

    /// dt 外推：`p += v·dt + ½a·dt²`、`v += a·dt`。
    #[test]
    fn reference_setpoint_is_extrapolated_by_dt() {
        let now = Instant::now();
        let mut frames = ControlFrames::default();
        let raw = raw(1.);
        frames.observe_odom(&raw, now);
        frames.observe_corrected(raw, now);
        let reference = ReferenceMessage {
            position_x: 1.,
            velocity_x: 2.,
            acceleration_x: 3.,
            ..Default::default()
        };
        let dt = 0.5;
        let r = frames
            .reference(&reference, now, Duration::from_millis(500), dt)
            .unwrap();
        assert!((r.position.x - 2.375).abs() < 1e-6, "{:?}", r.position);
        assert!((r.velocity.x - 3.5).abs() < 1e-6, "{:?}", r.velocity);
        assert!(
            (r.acceleration.x - 3.0).abs() < 1e-6,
            "{:?}",
            r.acceleration
        );
        let r0 = frames
            .reference(&reference, now, Duration::from_millis(500), 0.0)
            .unwrap();
        assert!((r0.position.x - 1.0).abs() < 1e-6 && (r0.velocity.x - 2.0).abs() < 1e-6);
    }

    #[test]
    fn unsynchronized_and_repeated_samples_cannot_refresh_alignment() {
        let now = Instant::now();
        let mut frames = ControlFrames::default();
        frames.observe_corrected(raw(2.), now);
        frames.observe_odom(&raw(1.), now);
        let received = |frames: &ControlFrames| frames.alignment.current().map(|(_, stamp)| stamp);
        assert!(received(&frames).is_none());
        frames.observe_odom(&raw(2.), now);
        assert_eq!(received(&frames), Some(now));
        frames.observe_corrected(raw(2.), now + Duration::from_secs(1));
        assert_eq!(received(&frames), Some(now));
    }
}
