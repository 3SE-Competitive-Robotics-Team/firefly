//! 飞控上报姿态：控制的唯一姿态来源，角速率另取 FI 帧。
use firefly_pubsub::attitude::FcAttitudeMessage;
use nalgebra::UnitQuaternion;
use std::time::{Duration, Instant};

const FC_ATTITUDE_STALE_LIMIT: Duration = Duration::from_millis(100);

// The FC publishes every 10 ms. Allow scheduling jitter while detecting a missing FA frame.
const FC_ATTITUDE_MAX_INTERVAL: f64 = 0.015;

#[derive(Clone, Copy)]
pub struct Attitude {
    pub timestamp: f64,
    pub rotation: UnitQuaternion<f32>,
    received: Instant,
    session: u64,
    sequence: u64,
}

#[derive(Clone, Copy, Default)]
pub struct FcAttitude {
    latest: Option<Attitude>,
    continuous_since: Option<f64>,
    session_changed: bool,
}

impl FcAttitude {
    pub fn observe(&mut self, msg: FcAttitudeMessage, now: Instant) {
        if msg.session == 0 || self.session_changed {
            return;
        }
        if self.latest.is_some_and(|last| last.session != msg.session) {
            self.session_changed = true;
            log::error!("飞控姿态会话改变，需重启 pilot");
            return;
        }
        if self
            .latest
            .is_some_and(|last| msg.timestamp <= last.timestamp || msg.sequence == last.sequence)
        {
            return;
        }
        let pose = firefly_base::RigidTransform::from_parts(
            firefly_base::FrameId::ODOM,
            firefly_base::FrameId::BODY,
            [0.; 3],
            msg.quat_xyzw,
        );
        let Ok(pose) = pose else {
            self.continuous_since = None;
            return;
        };
        if !msg.timestamp.is_finite() || msg.timestamp < 0. || msg.timestamp != msg.posterior_time {
            self.continuous_since = None;
            return;
        }
        if self.latest.is_none_or(|last| {
            msg.sequence != last.sequence.wrapping_add(1)
                || msg.timestamp - last.timestamp > FC_ATTITUDE_MAX_INTERVAL
        }) {
            self.continuous_since = None;
        }
        self.continuous_since.get_or_insert(msg.timestamp);
        self.latest = Some(Attitude {
            timestamp: msg.timestamp,
            rotation: pose.isometry().rotation.cast(),
            received: now,
            session: msg.session,
            sequence: msg.sequence,
        });
    }

    pub fn session_ok(self) -> bool {
        !self.session_changed
            && self
                .latest
                .zip(self.continuous_since)
                .is_some_and(|(last, since)| last.timestamp - since >= FC_ATTITUDE_MAX_INTERVAL)
    }

    pub fn fresh(self, imu_time: f64) -> Option<Attitude> {
        self.latest.filter(|sample| {
            !self.session_changed
                && self.continuous_since.is_some()
                && sample.received.elapsed() <= FC_ATTITUDE_STALE_LIMIT
                && (sample.timestamp - imu_time).abs() <= FC_ATTITUDE_STALE_LIMIT.as_secs_f64()
        })
    }

    pub fn reception_age(self) -> Option<std::time::Duration> {
        self.latest.map(|sample| sample.received.elapsed())
    }

    pub fn timestamp(self) -> Option<f64> {
        self.latest.map(|sample| sample.timestamp)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn sample(timestamp: f64, sequence: u64) -> FcAttitudeMessage {
        FcAttitudeMessage::new(timestamp, 7, sequence, [0., 0., 0., 1.])
    }

    #[test]
    fn sequence_and_capture_gaps_require_a_continuous_streak() {
        let mut attitude = FcAttitude::default();
        let now = Instant::now();
        for (timestamp, sequence) in [(1.00, 0), (1.01, 1), (1.02, 2)] {
            attitude.observe(sample(timestamp, sequence), now);
        }
        assert!(attitude.session_ok());
        attitude.observe(sample(1.03, 4), now);
        assert!(!attitude.session_ok());
        attitude.observe(sample(1.04, 5), now);
        attitude.observe(sample(1.05, 6), now);
        assert!(attitude.session_ok());
        attitude.observe(sample(1.07, 7), now);
        assert!(!attitude.session_ok());
    }

    #[test]
    fn freshness_checks_both_reception_and_capture_age() {
        let mut attitude = FcAttitude::default();
        let now = Instant::now();
        let received = now.checked_sub(Duration::from_millis(59)).unwrap();
        attitude.observe(sample(1., 0), received);
        assert!(attitude.fresh(1.006).is_some());
        assert!(attitude.fresh(1.099).is_some());
        assert!(attitude.fresh(1.101).is_none());
        let mut stale = FcAttitude::default();
        let received = now.checked_sub(Duration::from_millis(101)).unwrap();
        stale.observe(sample(1., 0), received);
        assert!(stale.fresh(1.006).is_none());
    }

    #[test]
    fn duplicates_and_invalid_pose_cannot_renew_freshness() {
        let mut attitude = FcAttitude::default();
        let now = Instant::now();
        attitude.observe(
            sample(1.00, 0),
            now.checked_sub(FC_ATTITUDE_STALE_LIMIT * 2).unwrap(),
        );
        attitude.observe(sample(1.00, 0), now);
        assert!(attitude.fresh(1.00).is_none());
        let mut invalid = sample(1.01, 1);
        invalid.quat_xyzw[0] = f64::NAN;
        attitude.observe(invalid, now);
        assert!(attitude.fresh(1.01).is_none());
        attitude.observe(sample(1.02, 2), now);
        assert!(attitude.fresh(1.02).is_some());
        assert!(attitude.fresh(1.13).is_none());
    }
}
