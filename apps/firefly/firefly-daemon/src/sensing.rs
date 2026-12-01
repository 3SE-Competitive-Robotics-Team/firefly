//! 感知初始化健康判据：VIO 与深度同时连续健康才允许交接。

use crate::bus::Bus;
use nalgebra::Vector3;
use std::time::{Duration, Instant};

const VIO_HOLD: Duration = Duration::from_secs(1);
const POSTERIOR_AGE_MAX_S: f64 = 0.1;
const STEREO_LANDMARKS_MIN: u32 = 40;
const DRIFT_WINDOW_S: f64 = 1.;
const DRIFT_MAX_M: f64 = 0.03;

#[derive(Default)]
pub struct Sensing {
    vio_since: Option<Instant>,
    drift_anchor: Option<(f64, Vector3<f64>)>,
}

impl Sensing {
    pub fn reset(&mut self) {
        *self = Self::default();
    }

    /// 返回 VIO 与深度是否都已连续健康一个保持窗口。
    pub fn observe(&mut self, bus: &Bus) -> bool {
        let now = Instant::now();
        if self.vio(bus) {
            self.vio_since.get_or_insert(now);
        } else {
            self.vio_since = None;
            self.drift_anchor = None;
        }
        self.vio_since
            .is_some_and(|since| now.duration_since(since) >= VIO_HOLD)
            && bus
                .fc
                .within(Duration::from_millis(250))
                .is_some_and(|fc| bus.depth_health.ready(fc.timestamp))
    }

    fn vio(&mut self, bus: &Bus) -> bool {
        let (Some(attitude), Some(odom)) = (bus.attitude.fresh(), bus.odom.fresh()) else {
            return false;
        };
        if attitude.session == 0
            || !odom.is_initialized
            || !(0.0..=POSTERIOR_AGE_MAX_S)
                .contains(&(attitude.timestamp - attitude.posterior_time))
            || attitude.stereo_landmarks < STEREO_LANDMARKS_MIN
            || (attitude.timestamp - odom.timestamp).abs() > POSTERIOR_AGE_MAX_S
        {
            return false;
        }
        let position = Vector3::new(odom.position_x, odom.position_y, odom.position_z);
        if !position.iter().all(|v| v.is_finite()) {
            return false;
        }
        match self.drift_anchor {
            None => self.drift_anchor = Some((odom.timestamp, position)),
            Some((stamp, anchor)) if odom.timestamp >= stamp + DRIFT_WINDOW_S => {
                let drifting = (position - anchor).norm() > DRIFT_MAX_M;
                self.drift_anchor = Some((odom.timestamp, position));
                if drifting {
                    return false;
                }
            }
            Some(_) => {}
        }
        true
    }
}
