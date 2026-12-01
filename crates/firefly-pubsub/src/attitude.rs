//! VIO 后验与飞控姿态上报。
use iceoryx2::prelude::*;

pub const ATTITUDE_TOPIC: &str = "Firefly/VioAttitude";
/// 飞控的 100 Hz 姿态上报。
pub const FC_ATTITUDE_TOPIC: &str = "Firefly/FcAttitude";
pub const FC_ATTITUDE_BUFFER_SIZE: usize = 16;

/// Hamilton body→FC local level, in Firefly FLU axes. Both times are the capture time
/// in seconds on the IMU timeline. The sequence counts publications within a session.
#[repr(C)]
#[derive(Debug, Clone, Copy, ZeroCopySend)]
#[type_name("FireflyFcAttitude")]
pub struct FcAttitudeMessage {
    pub timestamp: f64,
    pub posterior_time: f64,
    pub session: u64,
    pub sequence: u64,
    pub quat_xyzw: [f64; 4],
}

impl FcAttitudeMessage {
    #[must_use]
    pub fn new(timestamp: f64, session: u64, sequence: u64, quat_xyzw: [f64; 4]) -> Self {
        Self {
            timestamp,
            posterior_time: timestamp,
            session,
            sequence,
            quat_xyzw,
        }
    }
}

/// Hamilton body→odom xyzw；角速度为标定及去偏后的机体系 rad/s。
/// `timestamp` 是预测的 IMU 时刻，`posterior_time` 是其 VIO 后验起点。
#[repr(C)]
#[derive(Debug, Clone, Copy, ZeroCopySend)]
#[type_name("FireflyVioAttitudeV2")]
pub struct AttitudeMessage {
    pub timestamp: f64,
    pub posterior_time: f64,
    pub session: u64,
    pub quat_xyzw: [f64; 4],
    pub angular_velocity: [f64; 3],
    pub gyro_bias: [f64; 3],
    /// Previously mapped landmarks matched in both cameras at `posterior_time`.
    pub stereo_landmarks: u32,
}

#[cfg(test)]
mod tests {
    #[test]
    fn fc_attitude_layout_and_capture_times() {
        use super::FcAttitudeMessage;
        let msg = FcAttitudeMessage::new(1.25, 2, 3, [0., 0., 0., 1.]);
        assert_eq!(std::mem::size_of::<FcAttitudeMessage>(), 64);
        assert_eq!(std::mem::offset_of!(FcAttitudeMessage, sequence), 24);
        assert_eq!(msg.timestamp, msg.posterior_time);
    }

    #[test]
    fn attitude_has_fixed_interprocess_layout() {
        use super::AttitudeMessage;
        assert_eq!(std::mem::size_of::<AttitudeMessage>(), 112);
        assert_eq!(std::mem::offset_of!(AttitudeMessage, stereo_landmarks), 104);
        assert_eq!(std::mem::offset_of!(AttitudeMessage, quat_xyzw), 24);
    }
}
