//! 感知初始化健康判据：VIO 与深度同时连续健康才允许交接。

use crate::bus::Bus;
use nalgebra::Vector3;
use std::time::{Duration, Instant};

const VIO_HOLD: Duration = Duration::from_secs(1);
const POSTERIOR_AGE_MAX_S: f64 = 0.1;
const STEREO_LANDMARKS_MIN: u32 = 40;
const DRIFT_WINDOW_S: f64 = 1.;
const DRIFT_MAX_M: f64 = 0.03;

#[derive(Clone, Copy, PartialEq, Eq)]
pub enum Readiness {
    Waiting,
    Preparing,
    Ready,
}

#[derive(Default)]
pub struct Sensing {
    vio_since: Option<Instant>,
    drift_anchor: Option<(f64, Vector3<f64>)>,
    pub longest_vio_hold: Duration,
    pub stale_posterior_ticks: u32,
    pub sparse_stereo_ticks: u32,
    pub drift_resets: u32,
}

impl Sensing {
    pub fn reset(&mut self) {
        *self = Self::default();
    }

    pub fn observe(&mut self, bus: &Bus) -> Readiness {
        let now = Instant::now();
        if !self.vio(bus) {
            self.vio_since = None;
            self.drift_anchor = None;
            return Readiness::Waiting;
        }
        let held = now.duration_since(*self.vio_since.get_or_insert(now));
        self.longest_vio_hold = self.longest_vio_hold.max(held);
        if held >= VIO_HOLD
            && bus
                .fc
                .within(Duration::from_millis(250))
                .is_some_and(|fc| bus.depth_health.ready(fc.timestamp))
        {
            Readiness::Ready
        } else {
            Readiness::Preparing
        }
    }

    fn vio(&mut self, bus: &Bus) -> bool {
        let (Some(attitude), Some(odom)) = (bus.attitude.fresh(), bus.odom.fresh()) else {
            return false;
        };
        let stale =
            !(0.0..=POSTERIOR_AGE_MAX_S).contains(&(attitude.timestamp - attitude.posterior_time));
        let sparse = attitude.stereo_landmarks < STEREO_LANDMARKS_MIN;
        self.stale_posterior_ticks += u32::from(stale);
        self.sparse_stereo_ticks += u32::from(sparse);
        if attitude.session == 0
            || !odom.is_initialized
            || stale
            || sparse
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
                    self.drift_resets += 1;
                    return false;
                }
            }
            Some(_) => {}
        }
        true
    }
}
