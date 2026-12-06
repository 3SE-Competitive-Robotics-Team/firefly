//! Pad 到里程计控制交接前的感知就绪判定。

use firefly_pubsub::{attitude::AttitudeMessage, odom::OdomMessage};

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Readiness {
    Waiting,
    Preparing,
    Ready,
}

impl Readiness {
    pub fn from_inputs(
        attitude: Option<AttitudeMessage>,
        odom: Option<OdomMessage>,
        depth_ready: bool,
    ) -> Self {
        let (Some(attitude), Some(odom)) = (attitude, odom) else {
            return Self::Waiting;
        };
        let posterior_age = attitude.timestamp - attitude.posterior_time;
        if attitude.session == 0
            || !odom.is_initialized
            || !posterior_age.is_finite()
            || posterior_age < 0.
            || ![
                odom.timestamp,
                odom.position_x,
                odom.position_y,
                odom.position_z,
            ]
            .into_iter()
            .all(f64::is_finite)
        {
            return Self::Waiting;
        }
        if depth_ready {
            Self::Ready
        } else {
            Self::Preparing
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn initialized_vio_can_hand_over_as_soon_as_depth_is_ready() {
        let attitude = AttitudeMessage {
            timestamp: 3.,
            posterior_time: 2.5,
            session: 1,
            quat_xyzw: [0., 0., 0., 1.],
            angular_velocity: [0.; 3],
            gyro_bias: [0.; 3],
            stereo_landmarks: 0,
        };
        let mut odom = OdomMessage {
            timestamp: 2.8,
            is_initialized: true,
            ..Default::default()
        };
        let readiness = |odom, depth| Readiness::from_inputs(Some(attitude), Some(odom), depth);
        assert_eq!(readiness(odom, false), Readiness::Preparing);
        assert_eq!(readiness(odom, true), Readiness::Ready);
        odom.timestamp += 1.;
        odom.position_x += 0.1;
        assert_eq!(readiness(odom, true), Readiness::Ready);
        odom.is_initialized = false;
        assert_eq!(readiness(odom, true), Readiness::Waiting);
    }
}
