//! Pad 到里程计控制交接前的感知就绪判定。

use firefly_pubsub::{attitude::AttitudeMessage, odom::OdomMessage};

#[derive(Clone, Copy, PartialEq, Eq)]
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
