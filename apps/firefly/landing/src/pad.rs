//! pad 阶段闭环：由 H 观测直接产生 pad 系里程计、参考与状态。
//!
//! 起飞与降落期间 VIO 关停，机体位置来自 H 标记：把 `体←H` 反解成 pad 系位置。
//! 参考与位置反馈都使用 pad 系，参考按速度上限趋近目标点。

use firefly_pubsub::{
    landing::{LandingCommand, LandingStatusMessage, PadPhase, PadTarget},
    odom::OdomMessage,
    reference::ReferenceMessage,
};
use nalgebra::{UnitQuaternion, Vector3};

/// 水平合速度上限（m/s）。
const MAX_HORIZONTAL_M_S: f64 = 0.4;
/// 垂直速度上限（m/s）。
const MAX_VERTICAL_M_S: f64 = 0.3;
/// 位置环增益（1/s）。
const POSITION_GAIN: f64 = 1.5;
/// 到位判据：水平与垂直残差（m）。
const ARRIVE_M: f64 = 0.05;
/// 触地判据：离地高度（m）。
const TOUCHDOWN_M: f64 = 0.08;

/// 一次 H 观测在 pad 系中的位姿。
#[derive(Clone, Copy, Debug)]
pub struct PadFix {
    pub timestamp: f64,
    /// pad 系机体位置（米）。
    pub position: Vector3<f64>,
    /// pad 系偏航（rad）。
    pub yaw: f64,
    pub visible: bool,
}

#[allow(clippy::struct_excessive_bools)]
pub struct PadController {
    phase: PadPhase,
    target: PadTarget,
    /// 接管瞬间锁存的参考航向，pad 段恒定。
    yaw0: f64,
    yaw_locked: bool,
    /// 首个带飞控航向的观测补齐指令到达时缺失的航向。
    lock_pending: bool,
    descent_m_s: f64,
    last_position: Vector3<f64>,
    last_yaw: f64,
    last_measurement: f64,
    measured_velocity: Vector3<f64>,
    /// 至少获得过一次有效 H 观测；参考/里程计从此时开始发布。
    seen: bool,
}

impl Default for PadController {
    fn default() -> Self {
        Self {
            phase: PadPhase::Idle,
            target: PadTarget {
                x: 0.,
                y: 0.,
                z: 1.,
            },
            yaw0: 0.,
            yaw_locked: false,
            lock_pending: false,
            descent_m_s: 0.3,
            last_position: Vector3::zeros(),
            last_yaw: 0.,
            last_measurement: 0.,
            measured_velocity: Vector3::zeros(),
            seen: false,
        }
    }
}

impl PadController {
    #[cfg(test)]
    #[must_use]
    pub fn phase(&self) -> PadPhase {
        self.phase
    }

    pub fn align_preview_heading(&mut self, yaw: f64) {
        if self.phase == PadPhase::Holding && yaw.is_finite() {
            self.yaw0 = yaw;
            self.yaw_locked = true;
            self.lock_pending = false;
        }
    }

    /// 应用一条指令；`yaw` 是实测飞控航向。
    /// 返回是否发生了相位变化。
    pub fn command(&mut self, command: LandingCommand, yaw: f64) -> bool {
        let previous = self.phase;
        match command {
            LandingCommand::Takeoff { target } => {
                self.target = target;
                // 每次起飞都以解锁瞬间的航向为新参考，期间不再改写。
                self.lock_pending = !yaw.is_finite();
                self.yaw_locked = yaw.is_finite();
                self.yaw0 = if yaw.is_finite() { yaw } else { 0. };
                self.phase = PadPhase::TakingOff;
            }
            LandingCommand::Hold { target } => {
                self.target = target;
                if !self.yaw_locked || self.phase == PadPhase::Fault {
                    self.lock_pending = !yaw.is_finite();
                    self.yaw_locked = yaw.is_finite();
                    if yaw.is_finite() {
                        self.yaw0 = yaw;
                    }
                }
                self.phase = PadPhase::Holding;
            }
            LandingCommand::Land { descent_m_s } => {
                self.descent_m_s = descent_m_s.max(0.05);
                if !self.yaw_locked {
                    self.lock_pending = !yaw.is_finite();
                    self.yaw_locked = yaw.is_finite();
                    if yaw.is_finite() {
                        self.yaw0 = yaw;
                    }
                }
                self.phase = PadPhase::Landing;
            }
            LandingCommand::Abort => {
                self.phase = PadPhase::Fault;
            }
            LandingCommand::Release => *self = Self::default(),
        }
        self.phase != previous
    }

    fn observe(&mut self, fix: PadFix) {
        let interval = fix.timestamp - self.last_measurement;
        if interval > 0. {
            self.measured_velocity = if self.seen && interval <= 0.3 {
                (fix.position - self.last_position) / interval
            } else {
                Vector3::zeros()
            };
            self.last_measurement = fix.timestamp;
        }
        self.last_position = fix.position;
        self.last_yaw = fix.yaw;
        self.seen = true;
    }

    /// 由最新 H 观测推进一拍。观测缺失时保持上一次位置并把速度归零。
    pub fn step(&mut self, fix: Option<PadFix>, dt: f64, ground_gate: bool) -> Step {
        let dt = dt.clamp(1e-3, 0.5);
        let mut step = Step {
            phase: self.phase,
            visible: false,
            has_pose: self.seen,
            touchdown: false,
            target: self.target,
            position: self.last_position,
            measured: self.last_position,
            measured_at: self.last_measurement,
            measured_velocity: self.measured_velocity,
            velocity: Vector3::zeros(),
            yaw: if self.yaw_locked {
                self.yaw0
            } else {
                self.last_yaw
            },
            actual_yaw: self.last_yaw,
        };
        let Some(fix) = fix
            .filter(|f| f.visible && f.position.iter().all(|v| v.is_finite()) && f.yaw.is_finite())
        else {
            return step;
        };
        self.observe(fix);
        step.visible = true;
        step.position = fix.position;
        step.measured = fix.position;
        step.measured_at = self.last_measurement;
        step.measured_velocity = self.measured_velocity;
        step.actual_yaw = fix.yaw;
        if self.lock_pending {
            self.yaw0 = fix.yaw;
            self.yaw_locked = true;
            self.lock_pending = false;
        }
        if self.yaw_locked {
            step.yaw = self.yaw0;
        } else {
            self.yaw0 = fix.yaw;
            step.yaw = fix.yaw;
        }
        match self.phase {
            PadPhase::TakingOff => {
                let error = Vector3::new(
                    self.target.x - fix.position.x,
                    self.target.y - fix.position.y,
                    self.target.z - fix.position.z,
                );
                let horizontal = error.xy();
                let clamped = if horizontal.norm() > MAX_HORIZONTAL_M_S / POSITION_GAIN {
                    horizontal.normalize() * (MAX_HORIZONTAL_M_S / POSITION_GAIN)
                } else {
                    horizontal
                };
                let vertical = error.z.clamp(
                    -MAX_VERTICAL_M_S / POSITION_GAIN,
                    MAX_VERTICAL_M_S / POSITION_GAIN,
                );
                let advance = Vector3::new(clamped.x, clamped.y, vertical);
                step.velocity = advance * POSITION_GAIN;
                step.position = fix.position + advance;
                if error.xy().norm() <= ARRIVE_M && error.z.abs() <= ARRIVE_M {
                    self.phase = PadPhase::Holding;
                }
            }
            PadPhase::Holding => {
                step.position = Vector3::new(self.target.x, self.target.y, self.target.z);
                step.velocity = Vector3::zeros();
            }
            PadPhase::Landing => {
                let descent = fix.position.z.min(self.descent_m_s * dt);
                let descent = descent.max(0.);
                step.position = Vector3::new(
                    self.target.x,
                    self.target.y,
                    (fix.position.z - descent).max(0.),
                );
                step.velocity = Vector3::new(0., 0., -descent / dt);
                if fix.position.z <= TOUCHDOWN_M && ground_gate {
                    step.position.z = fix.position.z;
                    step.velocity.z = 0.;
                    step.touchdown = true;
                }
            }
            PadPhase::Idle | PadPhase::Fault => {
                step.position = fix.position;
                step.velocity = Vector3::zeros();
            }
        }
        step.phase = self.phase;
        step
    }
}

/// 一拍的输出。
#[allow(clippy::struct_excessive_bools)]
#[derive(Clone, Copy, Debug)]
pub struct Step {
    pub phase: PadPhase,
    pub visible: bool,
    /// 本次 pad 阶段已获得过有效观测；参考与 pad 里程计只在这之后发布。
    pub has_pose: bool,
    pub touchdown: bool,
    pub target: PadTarget,
    /// pad 系参考位置（米）。
    pub position: Vector3<f64>,
    /// pad 系实测位置（米）。
    pub measured: Vector3<f64>,
    pub measured_at: f64,
    measured_velocity: Vector3<f64>,
    pub velocity: Vector3<f64>,
    /// 参考航向（rad）。
    pub yaw: f64,
    /// 实测航向（rad）。
    pub actual_yaw: f64,
}

impl Default for Step {
    fn default() -> Self {
        Self {
            phase: PadPhase::Idle,
            visible: false,
            has_pose: false,
            touchdown: false,
            target: PadTarget {
                x: 0.,
                y: 0.,
                z: 1.,
            },
            position: Vector3::zeros(),
            measured: Vector3::zeros(),
            measured_at: 0.,
            measured_velocity: Vector3::zeros(),
            velocity: Vector3::zeros(),
            yaw: 0.,
            actual_yaw: 0.,
        }
    }
}

impl Step {
    /// pad 系测量里程计。
    #[must_use]
    pub fn odom(&self, timestamp: f64) -> OdomMessage {
        let quaternion = UnitQuaternion::from_axis_angle(&Vector3::z_axis(), self.actual_yaw);
        OdomMessage {
            timestamp,
            is_initialized: true,
            position_x: self.measured.x,
            position_y: self.measured.y,
            position_z: self.measured.z,
            velocity_x: self.measured_velocity.x,
            velocity_y: self.measured_velocity.y,
            velocity_z: self.measured_velocity.z,
            quat_w: quaternion.w,
            quat_x: quaternion.i,
            quat_y: quaternion.j,
            quat_z: quaternion.k,
        }
    }

    /// pad 系参考与 pad 系位置反馈配对。
    #[must_use]
    pub fn reference(&self, timestamp: f64) -> ReferenceMessage {
        ReferenceMessage {
            timestamp,
            position_x: self.position.x,
            position_y: self.position.y,
            position_z: self.position.z,
            velocity_x: self.velocity.x,
            velocity_y: self.velocity.y,
            velocity_z: self.velocity.z,
            yaw: self.yaw,
            has_alignment: 1,
            ..Default::default()
        }
    }

    #[must_use]
    pub fn status(&self, timestamp: f64, command_timestamp: f64) -> LandingStatusMessage {
        LandingStatusMessage {
            timestamp,
            phase: self.phase.code(),
            height_m: self.measured.z,
            lateral_x: self.measured.x - self.target.x,
            lateral_y: self.measured.y - self.target.y,
            yaw: self.actual_yaw,
            reference_yaw: self.yaw,
            command_timestamp,
            target_visible: u32::from(self.visible),
            touchdown: u32::from(self.touchdown),
        }
    }
}

/// 从 `体←H` 的平移与偏航反解 pad 系机体位置。
#[must_use]
pub fn pad_position(body_from_h_translation: [f64; 3], yaw: f64) -> Option<Vector3<f64>> {
    let t = Vector3::from(body_from_h_translation);
    if !t.iter().all(|v| v.is_finite()) || !yaw.is_finite() {
        return None;
    }
    let (sin, cos) = yaw.sin_cos();
    // p_pad = -R_z(yaw) · t；竖直分量只翻转符号。
    Some(Vector3::new(
        -(cos * t.x - sin * t.y),
        -(sin * t.x + cos * t.y),
        -t.z,
    ))
}

#[cfg(test)]
mod tests {
    use super::*;

    fn fix(x: f64, y: f64, z: f64) -> PadFix {
        PadFix {
            timestamp: 1.,
            position: Vector3::new(x, y, z),
            yaw: 0.25,
            visible: true,
        }
    }

    #[test]
    fn takeoff_locks_heading_and_reaches_target() {
        let mut pad = PadController::default();
        pad.command(
            LandingCommand::Takeoff {
                target: PadTarget {
                    x: 0.,
                    y: 0.,
                    z: 1.,
                },
            },
            0.25,
        );
        let mut height = 0.;
        for _ in 0..400 {
            let step = pad.step(Some(fix(0., 0., height)), 0.1, false);
            height = step.position.z;
            assert!((step.yaw - 0.25).abs() < 1e-12);
        }
        assert_eq!(pad.phase(), PadPhase::Holding);
        assert!((height - 1.).abs() < 0.05);
    }

    #[test]
    fn landing_stops_at_touchdown() {
        let mut pad = PadController::default();
        pad.command(LandingCommand::Land { descent_m_s: 0.3 }, 0.);
        let in_old_deadband = pad.step(Some(fix(0., 0., 0.07)), 0.1, false);
        assert!(!in_old_deadband.touchdown);
        assert!(in_old_deadband.velocity.z < 0.);
        let mut height = 0.4;
        for _ in 0..50 {
            let step = pad.step(Some(fix(0., 0., height)), 0.1, false);
            height = step.position.z;
        }
        let step = pad.step(Some(fix(0., 0., 0.05)), 0.1, true);
        assert!(step.touchdown);
        assert_eq!(step.phase, PadPhase::Landing);
        let retry = pad.step(Some(fix(0., 0., 0.07)), 0.1, false);
        assert!(!retry.touchdown);
        assert!(retry.velocity.z < 0.);
    }

    #[test]
    fn abort_cancels_descent_even_after_reacquiring_h() {
        let mut pad = PadController::default();
        pad.command(LandingCommand::Land { descent_m_s: 0.3 }, 0.);
        let descending = pad.step(Some(fix(0., 0., 0.5)), 0.1, false);
        assert!(descending.velocity.z < 0.);
        pad.command(LandingCommand::Abort, 0.);
        let blind = pad.step(None, 0.1, false);
        assert_eq!(blind.phase, PadPhase::Fault);
        assert_eq!(blind.velocity, Vector3::zeros());
        let reacquired = pad.step(Some(fix(0., 0., 0.05)), 0.1, true);
        assert_eq!(reacquired.phase, PadPhase::Fault);
        assert_eq!(reacquired.position, reacquired.measured);
        assert_eq!(reacquired.velocity, Vector3::zeros());
        assert!(!reacquired.touchdown);
    }

    #[test]
    fn blind_low_landing_holds_last_height() {
        let mut pad = PadController::default();
        pad.command(LandingCommand::Land { descent_m_s: 0.3 }, 0.);
        pad.step(Some(fix(0., 0., 0.2)), 0.1, false);
        let held = pad.step(None, 0.1, false);
        assert!(!held.touchdown);
        assert!(held.velocity.norm() < 1e-12);
        assert!((held.position.z - 0.2).abs() < 1e-12);
        assert_eq!(held.phase, PadPhase::Landing);
    }

    #[test]
    fn missing_target_holds_last_measured_pose() {
        let mut pad = PadController::default();
        pad.command(
            LandingCommand::Takeoff {
                target: PadTarget {
                    x: 0.,
                    y: 0.,
                    z: 1.,
                },
            },
            0.25,
        );
        pad.step(Some(fix(0.1, 0., 0.2)), 0.1, false);
        let step = pad.step(None, 0.1, false);
        assert!(!step.visible);
        assert_eq!(step.phase, PadPhase::TakingOff);
        assert!(step.velocity.norm() < 1e-12);
        assert!((step.measured.x - 0.1).abs() < 1e-12);
        assert!((step.actual_yaw - 0.25).abs() < 1e-12);
    }

    #[test]
    fn body_translation_turns_into_pad_position() {
        let p = pad_position([0., -1.5, -1.], 0.).unwrap();
        assert!((p - Vector3::new(0., 1.5, 1.)).norm() < 1e-12);
        let p = pad_position([0., -1.5, -1.], std::f64::consts::FRAC_PI_2).unwrap();
        assert!((p - Vector3::new(-1.5, 0., 1.)).norm() < 1e-12);
    }
}
