//! 视觉降落目标：与图像时刻配对的 odom 系机体接触位置。
use iceoryx2::prelude::*;
pub const LANDING_TARGET_TOPIC: &str = "Firefly/LandingTarget";

#[repr(C)]
#[derive(Clone, Copy, Debug, Default, ZeroCopySend)]
#[type_name("FireflyLandingTargetMessageV2")]
pub struct LandingTargetMessage {
    pub timestamp: f64,
    pub session: u64,
    pub position: [f64; 3],
    pub reprojection_px: f64,
    pub confidence: f64,
    /// red=0，blue=1。
    pub team: u32,
    pub valid: u32,
    /// 原始图像六自由度观测可用（0/1），时间与图像采集时刻一致。
    pub h_pose_valid: u32,
    /// H 图案中心在 FLU 机体系中的位置，米。
    pub body_from_h_translation: [f64; 3],
    /// 机体 ← H 的 xyzw；右乘 H 系绕 Z 的半周旋转为等价观测。
    pub body_from_h_xyzw: [f64; 4],
    pub h_pose_reprojection_px: f64,
}

/// pad 阶段指令通道：mission daemon → landing。
pub const LANDING_COMMAND_TOPIC: &str = "Firefly/LandingCommand";
/// pad 阶段状态通道：landing → mission daemon。
pub const LANDING_STATUS_TOPIC: &str = "Firefly/LandingStatus";
/// pad 位置反馈与参考由 landing 单独发布。
pub const PAD_ODOMETRY_TOPIC: &str = "Firefly/PadOdometry";
pub const PAD_REFERENCE_TOPIC: &str = "Firefly/PadReference";

/// pad 系目标点：原点在 H 中心，`x` 沿场地、`z` 向上，单位米。
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct PadTarget {
    pub x: f64,
    pub y: f64,
    pub z: f64,
}

/// pad 阶段指令。`Land` 不带目标点，`Abort` 不带参数，避免出现无意义的字段。
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum LandingCommand {
    /// 起飞到目标点；航向保持锁存量，不旋转。
    Takeoff { target: PadTarget },
    /// 在目标点保持。
    Hold { target: PadTarget },
    /// 从当前位置按给定下降率降落。
    Land { descent_m_s: f64 },
    /// 中止动作并保持最后位置。
    Abort,
    /// 结束本次 pad 控制与测量。
    Release,
}

/// 指令在线编码（对应 [`LandingCommand`] 的变体）。
pub mod landing_command_kind {
    pub const TAKEOFF: u8 = 1;
    pub const HOLD: u8 = 2;
    pub const LAND: u8 = 3;
    pub const ABORT: u8 = 4;
    pub const RELEASE: u8 = 5;
}

#[repr(C)]
#[derive(Clone, Copy, Debug, Default, ZeroCopySend)]
#[type_name("FireflyLandingCommandMessage")]
pub struct LandingCommandMessage {
    pub timestamp: f64,
    pub kind: u8,
    pub pad_x: f64,
    pub pad_y: f64,
    pub pad_z: f64,
    pub descent_m_s: f64,
}

impl LandingCommand {
    /// 编码为在线消息；未使用的字段写 0。
    #[must_use]
    pub fn encode(self, timestamp: f64) -> LandingCommandMessage {
        let mut message = LandingCommandMessage {
            timestamp,
            ..Default::default()
        };
        match self {
            Self::Takeoff { target } | Self::Hold { target } => {
                message.kind = if matches!(self, Self::Takeoff { .. }) {
                    landing_command_kind::TAKEOFF
                } else {
                    landing_command_kind::HOLD
                };
                message.pad_x = target.x;
                message.pad_y = target.y;
                message.pad_z = target.z;
            }
            Self::Land { descent_m_s } => {
                message.kind = landing_command_kind::LAND;
                message.descent_m_s = descent_m_s;
            }
            Self::Abort => message.kind = landing_command_kind::ABORT,
            Self::Release => message.kind = landing_command_kind::RELEASE,
        }
        message
    }

    /// 解码在线消息；未知编码或非有限参数返回 `None`。
    #[must_use]
    pub fn decode(message: &LandingCommandMessage) -> Option<Self> {
        match message.kind {
            landing_command_kind::TAKEOFF => Some(Self::Takeoff {
                target: PadTarget {
                    x: message.pad_x,
                    y: message.pad_y,
                    z: message.pad_z,
                },
            }),
            landing_command_kind::HOLD => Some(Self::Hold {
                target: PadTarget {
                    x: message.pad_x,
                    y: message.pad_y,
                    z: message.pad_z,
                },
            }),
            landing_command_kind::LAND => Some(Self::Land {
                descent_m_s: message.descent_m_s,
            }),
            landing_command_kind::ABORT => Some(Self::Abort),
            landing_command_kind::RELEASE => Some(Self::Release),
            _ => None,
        }
    }
}

/// landing 的 pad 阶段。
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum PadPhase {
    Idle,
    TakingOff,
    Holding,
    Landing,
    Fault,
}

impl PadPhase {
    #[must_use]
    pub const fn code(self) -> u8 {
        match self {
            Self::Idle => 0,
            Self::TakingOff => 1,
            Self::Holding => 2,
            Self::Landing => 3,
            Self::Fault => 4,
        }
    }
    #[must_use]
    pub const fn from_code(code: u8) -> Option<Self> {
        match code {
            0 => Some(Self::Idle),
            1 => Some(Self::TakingOff),
            2 => Some(Self::Holding),
            3 => Some(Self::Landing),
            4 => Some(Self::Fault),
            _ => None,
        }
    }
    #[must_use]
    pub const fn name(self) -> &'static str {
        match self {
            Self::Idle => "IDLE",
            Self::TakingOff => "TAKING_OFF",
            Self::Holding => "HOLDING",
            Self::Landing => "LANDING",
            Self::Fault => "FAULT",
        }
    }
}

#[repr(C)]
#[derive(Clone, Copy, Debug, Default, ZeroCopySend)]
#[type_name("FireflyLandingStatusMessageV2")]
pub struct LandingStatusMessage {
    pub timestamp: f64,
    pub phase: u8,
    /// H 尺度测得的离地高度（米）。
    pub height_m: f64,
    /// 相对目标点的水平残差（pad 系，米）。
    pub lateral_x: f64,
    pub lateral_y: f64,
    /// 当前航向（rad，来自姿态源）。
    pub yaw: f64,
    /// 当前 pad 段锁存的参考航向（rad）。
    pub reference_yaw: f64,
    /// 当前状态对应的 landing 指令时间戳。
    pub command_timestamp: f64,
    /// H 当前可见（0/1）。
    pub target_visible: u32,
    /// 已判定触地（0/1）。
    pub touchdown: u32,
}

/// 交接 A 的 `pad ← odom`：daemon 发布，planner 绑定场地固定层。
pub const PAD_ALIGNMENT_TOPIC: &str = "Firefly/PadAlignment";

#[repr(C)]
#[derive(Clone, Copy, Debug, Default, ZeroCopySend)]
#[type_name("FireflyPadAlignmentMessage")]
pub struct PadAlignmentMessage {
    /// 同一采样时刻的 VIO 测量时间（秒）。
    pub timestamp: f64,
    /// pad ← odom 平移（米）。
    pub translation: [f64; 3],
    /// pad ← odom 旋转 xyzw。
    pub rotation: [f64; 4],
}
