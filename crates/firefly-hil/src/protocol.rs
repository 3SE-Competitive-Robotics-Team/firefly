//! 帧头长度为 [`HEADER_LEN`]，所有多字节字段为小端；消息方向由 [`Kind::link`] 定义。
//! 大消息的分片与重组契约见 [`crate::frame`]。
//! 传感器与状态消息沿用仿真时间轴；跨机新鲜度由接收端按本机单调时钟判断。

use std::io;

use firefly_pubsub::activity::ActivityMessage;
use firefly_pubsub::attitude::{AttitudeMessage, FcAttitudeMessage};
use firefly_pubsub::camera::{
    DOWN_SIZE, DepthImageMessage, GrayImageMessage, IMAGE_HEIGHT, IMAGE_SIZE, IMAGE_WIDTH,
};
use firefly_pubsub::command::CommandMessage;
use firefly_pubsub::fc_status::FcStatusMessage;
use firefly_pubsub::goal::GoalMessage;
use firefly_pubsub::imu::ImuMessage;
use firefly_pubsub::landing::LandingTargetMessage;
use firefly_pubsub::log::{LogMessage, TAG_MAX, TEXT_MAX};
use firefly_pubsub::navigation::NavigationMessage;
use firefly_pubsub::odom::{OdomMessage, VioPrediction};
use firefly_pubsub::plant::AirframeMessage;
use firefly_pubsub::reference::ReferenceMessage;
use firefly_pubsub::sticks::SticksMessage;
use firefly_pubsub::trajectory::PlannerStatusMessage;
use firefly_pubsub::viz::{
    ARROWS_MAX, BINS_MAX, ENTITY_MAX, POINTS_MAX, SCALARS_MAX, ScalarMessage, VOXELS_MAX,
    VizMessage, VoxelMessage, kind as viz_kind,
};

pub const MAGIC: [u8; 4] = *b"FHL1";
/// 当前协议版本；接收端拒绝版本不一致的帧，主机与板端同步部署。
pub const VERSION: u16 = 19;
pub const HEADER_LEN: usize = 48;
/// Maximum serialized JSON request or reply, excluding its 8-byte correlation ID.
pub const MISSION_BODY_MAX: usize = 8192;
/// 单帧负载上限（字节）；大消息按此分片，限制单次 USB 传输的排队时延。
pub const MAX_FRAGMENT: usize = 16 * 1024;
/// 单条重组消息上限（字节）；深度图 320×240×f32 约 300KiB。
pub const MAX_MESSAGE: usize = 512 * 1024;
pub const MAX_IMU_BATCH: usize = 64;
/// 图像分块头长度：时间戳 8 + 传感器 1 + 图像号 4 + 块下标 2 + 块总数 2。
pub const IMAGE_CHUNK_HEADER_LEN: usize = 17;
pub const IMAGE_CHUNK_DATA_MAX: usize = MAX_FRAGMENT - 64;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Link {
    /// 传感器与指令下行：主机 → 板端。
    Sensor,
    /// 控制与遥测上行：板端 → 主机。
    Actuator,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(u16)]
pub enum Kind {
    /// 主机握手：协议版本、会话号与角色。
    Hello = 1,
    /// 板端握手应答：板端会话号、运行时长与端点状态。
    HelloAck = 2,
    Imu = 3,
    GrayLeft = 4,
    GrayRight = 5,
    Depth = 6,
    Airframe = 7,
    Sticks = 8,
    Odometry = 9,
    CorrectedOdometry = 10,
    VioAttitude = 11,
    Command = 12,
    Goal = 13,
    Scalar = 14,
    Log = 15,
    Stats = 16,
    Ping = 17,
    Pong = 18,
    Bye = 19,
    /// 图像分块（大图按块传输，块间可插高优先消息）。
    ImageChunk = 20,
    Reference = 21,
    PlannerStatus = 22,
    Navigation = 23,
    Viz = 24,
    Voxels = 25,
    LandingTarget = 26,
    /// 有时限的资源请求；SIL/HIL 共用同一消息。
    Activity = 27,
    FcStatus = 28,
    MissionRequest = 29,
    MissionReply = 30,
    VioPrediction = 31,
    FcAttitude = 32,
}

impl Kind {
    #[must_use]
    pub const fn id(self) -> u16 {
        self as u16
    }

    /// 从线上编码解析；未知编码返回 `None`。
    #[must_use]
    pub const fn from_id(id: u16) -> Option<Self> {
        Some(match id {
            1 => Self::Hello,
            2 => Self::HelloAck,
            3 => Self::Imu,
            4 => Self::GrayLeft,
            5 => Self::GrayRight,
            6 => Self::Depth,
            7 => Self::Airframe,
            8 => Self::Sticks,
            9 => Self::Odometry,
            10 => Self::CorrectedOdometry,
            11 => Self::VioAttitude,
            12 => Self::Command,
            13 => Self::Goal,
            14 => Self::Scalar,
            15 => Self::Log,
            16 => Self::Stats,
            17 => Self::Ping,
            18 => Self::Pong,
            19 => Self::Bye,
            20 => Self::ImageChunk,
            21 => Self::Reference,
            22 => Self::PlannerStatus,
            23 => Self::Navigation,
            24 => Self::Viz,
            25 => Self::Voxels,
            26 => Self::LandingTarget,
            27 => Self::Activity,
            28 => Self::FcStatus,
            29 => Self::MissionRequest,
            30 => Self::MissionReply,
            31 => Self::VioPrediction,
            32 => Self::FcAttitude,
            _ => return None,
        })
    }

    /// 该类型允许出现的端点。
    #[must_use]
    pub const fn link(self) -> Link {
        match self {
            Self::Imu
            | Self::FcAttitude
            | Self::GrayLeft
            | Self::GrayRight
            | Self::ImageChunk
            | Self::Airframe
            | Self::Hello
            | Self::Command
            | Self::Goal
            | Self::Activity
            | Self::Ping
            | Self::Bye
            | Self::MissionRequest => Link::Sensor,
            Self::HelloAck
            | Self::Depth
            | Self::Navigation
            | Self::Viz
            | Self::Voxels
            | Self::LandingTarget
            | Self::Reference
            | Self::PlannerStatus
            | Self::FcStatus
            | Self::VioPrediction
            | Self::Sticks
            | Self::Odometry
            | Self::CorrectedOdometry
            | Self::VioAttitude
            | Self::Scalar
            | Self::Log
            | Self::Stats
            | Self::Pong
            | Self::MissionReply => Link::Actuator,
        }
    }

    #[must_use]
    pub const fn name(self) -> &'static str {
        match self {
            Self::Hello => "hello",
            Self::HelloAck => "hello_ack",
            Self::Reference => "reference",
            Self::PlannerStatus => "planner_status",
            Self::FcStatus => "fc_status",
            Self::VioPrediction => "vio_prediction",
            Self::MissionRequest => "mission_request",
            Self::MissionReply => "mission_reply",
            Self::Navigation => "navigation",
            Self::Viz => "viz",
            Self::Voxels => "voxels",
            Self::Imu => "imu",
            Self::FcAttitude => "fc_attitude",
            Self::GrayLeft => "gray_left",
            Self::GrayRight => "gray_right",
            Self::Depth => "depth",
            Self::ImageChunk => "image_chunk",
            Self::Airframe => "airframe",
            Self::Sticks => "sticks",
            Self::Odometry => "odometry",
            Self::CorrectedOdometry => "corrected_odometry",
            Self::VioAttitude => "vio_attitude",
            Self::Command => "command",
            Self::Goal => "goal",
            Self::LandingTarget => "landing_target",
            Self::Activity => "activity",
            Self::Scalar => "scalar",
            Self::Log => "log",
            Self::Stats => "stats",
            Self::Ping => "ping",
            Self::Pong => "pong",
            Self::Bye => "bye",
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Header {
    pub kind: Kind,
    /// 发布端会话号；跨会话残留帧必须丢弃。
    pub session: u64,
    /// 消息序号（每条消息递增，分片共享同一序号）。
    pub seq: u64,
    /// 消息主时间戳（秒，发布端时钟域），仅用于诊断与统计。
    pub capture_time: f64,
    pub fragment_index: u16,
    pub fragment_count: u16,
    pub payload_len: u32,
}

/// 板端运行统计（板端 → 主机，1Hz）。
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Stats {
    pub sensor_messages: u64,
    pub command_messages: u64,
    pub control_messages: u64,
    pub telemetry_messages: u64,
    /// 板端丢弃的传感器图像数（旧帧被新帧替换）。
    pub dropped_images: u64,
    /// 板端检测到的 IMU 时间戳间隙（秒累计）。
    pub imu_gap_seconds: f64,
    pub uplink_backlog: u32,
    /// 板端最近一次收到主机数据距统计时刻的单调秒数。
    pub since_host_data_s: f64,
    /// 板端上行写超时或错误计数。
    pub uplink_errors: u64,
}

/// 图像分块头：同一 `image_id` 的块在板端拼回一张图。
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct ImageChunkHeader {
    /// 图像采集时间（秒）。
    pub timestamp: f64,
    /// 传感器：0 左目、1 右目、2 深度。
    pub sensor_id: u8,
    /// 图像号；新图号到达即丢弃未完成的旧图。
    pub image_id: u32,
    pub chunk_index: u16,
    pub chunk_count: u16,
}

impl ImageChunkHeader {
    pub const LEN: usize = IMAGE_CHUNK_HEADER_LEN;

    #[must_use]
    pub fn encode(&self) -> [u8; Self::LEN] {
        let mut out = [0_u8; Self::LEN];
        out[..8].copy_from_slice(&self.timestamp.to_le_bytes());
        out[8] = self.sensor_id;
        out[9..13].copy_from_slice(&self.image_id.to_le_bytes());
        out[13..15].copy_from_slice(&self.chunk_index.to_le_bytes());
        out[15..17].copy_from_slice(&self.chunk_count.to_le_bytes());
        out
    }

    /// 从完整块体解析；限制每块长度和每张图的块数，使快速重组路径有界。
    ///
    /// # Errors
    /// 长度不足、块数越界、块号越界、传感器号非法、块体过大或深度像素不完整。
    pub fn decode(body: &[u8]) -> io::Result<Self> {
        let raw: [u8; Self::LEN] = body
            .get(..Self::LEN)
            .and_then(|slice| slice.try_into().ok())
            .ok_or_else(|| io::Error::new(io::ErrorKind::InvalidData, "image chunk header"))?;
        let header = Self {
            timestamp: f64::from_le_bytes(raw[..8].try_into().unwrap_or_default()),
            sensor_id: raw[8],
            image_id: u32::from_le_bytes(raw[9..13].try_into().unwrap_or_default()),
            chunk_index: u16::from_le_bytes(raw[13..15].try_into().unwrap_or_default()),
            chunk_count: u16::from_le_bytes(raw[15..17].try_into().unwrap_or_default()),
        };
        if header.chunk_count == 0
            || header.chunk_index >= header.chunk_count
            || header.sensor_id > 3
        {
            return Err(io::Error::new(
                io::ErrorKind::InvalidData,
                "image chunk header",
            ));
        }
        let image_bytes = if header.sensor_id == 3 {
            DOWN_SIZE
        } else {
            IMAGE_SIZE * if header.sensor_id == 2 { 4 } else { 1 }
        };
        if usize::from(header.chunk_count) > image_bytes.div_ceil(IMAGE_CHUNK_DATA_MAX)
            || body.len() - Self::LEN > IMAGE_CHUNK_DATA_MAX
            || (header.sensor_id == 2 && !(body.len() - Self::LEN).is_multiple_of(4))
        {
            return Err(invalid("image chunk exceeds reassembly budget"));
        }
        Ok(header)
    }
}

#[derive(Clone, Debug, PartialEq)]
pub struct ImageChunk {
    pub header: ImageChunkHeader,
    /// 像素/深度字节；按块号顺序拼接。
    pub data: Vec<u8>,
}

/// 消息体写缓冲：字段按各消息的固定顺序追加，不含帧头。
type Output = Vec<u8>;

/// 每条消息自带消息体编解码；[`Message::encode`] 与 [`Message::decode`]
/// 只按变体分发，线上布局由各实现独占。
trait Wire: Sized {
    /// 追加消息体（不含帧头）。
    fn encode_body(&self, out: &mut Output);

    /// 解析消息体；`kind` 用于校验载荷与消息类型一致（仅灰度图区分左右目），
    /// 尾部多余字节由 [`Message::decode`] 统一拒绝。
    fn decode_body(kind: Kind, input: &mut Input<'_>) -> io::Result<Self>;
}

/// 协议消息。
///
/// 变体大小差异来自定长遥测结构；消息按值传递时只搬移几百字节，
/// 图像与深度已装箱。
#[allow(clippy::large_enum_variant)]
#[derive(Clone, Debug)]
pub enum Message {
    Hello(Hello),
    HelloAck(HelloAck),
    /// IMU 批次（至少一条）。
    Imu(Vec<ImuMessage>),
    FcAttitude(FcAttitudeMessage),
    /// 灰度图（装箱，避免 300KiB 消息按值搬移撑爆线程栈）。
    Gray(Box<GrayImageMessage>),
    Depth(Box<DepthImageMessage>),
    ImageChunk(ImageChunk),
    Airframe(AirframeMessage),
    Sticks(SticksMessage),
    Odometry(OdomMessage),
    CorrectedOdometry(OdomMessage),
    VioAttitude(AttitudeMessage),
    Command(CommandMessage),
    Goal(GoalMessage),
    Reference(ReferenceMessage),
    PlannerStatus(PlannerStatusMessage),
    FcStatus(FcStatusMessage),
    VioPrediction(VioPrediction),
    MissionRequest(u64, Vec<u8>),
    MissionReply(u64, Vec<u8>),
    Navigation(NavigationMessage),
    /// 空间诊断，仅编码有效数组元素。
    Viz(Box<VizMessage>),
    /// 体素分块，仅编码有效索引。
    Voxels(Box<VoxelMessage>),
    Scalar(ScalarMessage),
    /// 视觉降落目标，保持采集时间和 VIO 会话。
    LandingTarget(LandingTargetMessage),
    Activity(ActivityMessage),
    Log(LogMessage),
    Stats(Stats),
    Ping(u64),
    Pong(u64),
    /// 会话结束（`0` 正常，`1` 板端故障，`2` 主机取消）。
    Bye(u8),
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Hello {
    pub version: u16,
    pub role: u8,
    pub session: u64,
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct HelloAck {
    pub version: u16,
    /// 0 = 接受；非 0 为拒绝原因（1 版本不兼容，2 端点不可用，3 会话繁忙）。
    pub status: u8,
    /// 板端本次上电会话号（用于识别板端重启）。
    pub board_session: u64,
    pub uptime_s: f64,
}

pub const ROLE_HOST: u8 = 1;
pub const ROLE_BOARD: u8 = 2;

impl PartialEq for Message {
    /// 线上表示相同即相等；用于往返测试与重放比对。
    fn eq(&self, other: &Self) -> bool {
        self.kind() == other.kind() && self.encode() == other.encode()
    }
}

impl Message {
    #[must_use]
    pub const fn kind(&self) -> Kind {
        match self {
            Self::Hello(_) => Kind::Hello,
            Self::HelloAck(_) => Kind::HelloAck,
            Self::Imu(_) => Kind::Imu,
            Self::FcAttitude(_) => Kind::FcAttitude,
            Self::Gray(message) => {
                if message.sensor_id == 0 {
                    Kind::GrayLeft
                } else {
                    Kind::GrayRight
                }
            }
            Self::Depth(_) => Kind::Depth,
            Self::ImageChunk(_) => Kind::ImageChunk,
            Self::Airframe(_) => Kind::Airframe,
            Self::Sticks(_) => Kind::Sticks,
            Self::Odometry(_) => Kind::Odometry,
            Self::CorrectedOdometry(_) => Kind::CorrectedOdometry,
            Self::VioAttitude(_) => Kind::VioAttitude,
            Self::Command(_) => Kind::Command,
            Self::Goal(_) => Kind::Goal,
            Self::Reference(_) => Kind::Reference,
            Self::PlannerStatus(_) => Kind::PlannerStatus,
            Self::FcStatus(_) => Kind::FcStatus,
            Self::VioPrediction(_) => Kind::VioPrediction,
            Self::MissionRequest(..) => Kind::MissionRequest,
            Self::MissionReply(..) => Kind::MissionReply,
            Self::Navigation(_) => Kind::Navigation,
            Self::Viz(_) => Kind::Viz,
            Self::Voxels(_) => Kind::Voxels,
            Self::LandingTarget(_) => Kind::LandingTarget,
            Self::Activity(_) => Kind::Activity,
            Self::Scalar(_) => Kind::Scalar,
            Self::Log(_) => Kind::Log,
            Self::Stats(_) => Kind::Stats,
            Self::Ping(_) => Kind::Ping,
            Self::Pong(_) => Kind::Pong,
            Self::Bye(_) => Kind::Bye,
        }
    }

    /// 消息主时间戳（秒）；不携带时钟的消息返回 `-1`。
    #[must_use]
    pub fn capture_time(&self) -> f64 {
        match self {
            Self::Imu(samples) => samples.first().map_or(-1.0, |m| m.timestamp),
            Self::FcAttitude(m) => m.timestamp,
            Self::Gray(m) => m.timestamp,
            Self::Depth(m) => m.timestamp,
            Self::ImageChunk(m) => m.header.timestamp,
            Self::Airframe(m) => m.timestamp,
            Self::Sticks(m) => m.state_time,
            Self::Odometry(m) | Self::CorrectedOdometry(m) => m.timestamp,
            Self::VioAttitude(m) => m.timestamp,
            Self::Command(m) => m.timestamp,
            Self::Goal(m) => m.timestamp,
            Self::Reference(m) => m.timestamp,
            Self::PlannerStatus(m) => m.timestamp,
            Self::FcStatus(m) => m.timestamp,
            Self::VioPrediction(m) => m.timestamp,
            Self::Navigation(m) => m.odom.timestamp,
            Self::Viz(m) => m.timestamp,
            Self::Voxels(m) => m.timestamp,
            Self::LandingTarget(m) => m.timestamp,
            Self::Activity(m) => m.timestamp,
            Self::Scalar(m) => m.timestamp,
            Self::Log(m) => m.sim_time,
            Self::Hello(_)
            | Self::HelloAck(_)
            | Self::Stats(_)
            | Self::Ping(_)
            | Self::Pong(_)
            | Self::Bye(_)
            | Self::MissionRequest(..)
            | Self::MissionReply(..) => -1.0,
        }
    }

    /// 序列化消息体；帧头由 [`crate::frame`] 的写入端添加。
    #[must_use]
    pub fn encode(&self) -> Vec<u8> {
        let mut out = Output::new();
        match self {
            Self::Hello(message) => message.encode_body(&mut out),
            Self::HelloAck(message) => message.encode_body(&mut out),
            Self::Imu(samples) => samples.encode_body(&mut out),
            Self::FcAttitude(message) => message.encode_body(&mut out),
            Self::Gray(message) => message.encode_body(&mut out),
            Self::Depth(message) => message.encode_body(&mut out),
            Self::ImageChunk(message) => message.encode_body(&mut out),
            Self::Airframe(message) => message.encode_body(&mut out),
            Self::Sticks(message) => message.encode_body(&mut out),
            Self::Odometry(message) | Self::CorrectedOdometry(message) => {
                message.encode_body(&mut out);
            }
            Self::VioAttitude(message) => message.encode_body(&mut out),
            Self::Command(message) => message.encode_body(&mut out),
            Self::Goal(message) => message.encode_body(&mut out),
            Self::Reference(message) => message.encode_body(&mut out),
            Self::VioPrediction(message) => message.encode_body(&mut out),
            Self::FcStatus(message) => message.encode_body(&mut out),
            Self::PlannerStatus(message) => message.encode_body(&mut out),
            Self::Navigation(message) => message.encode_body(&mut out),
            Self::Viz(message) => message.encode_body(&mut out),
            Self::Voxels(message) => message.encode_body(&mut out),
            Self::Activity(message) => message.encode_body(&mut out),
            Self::LandingTarget(message) => message.encode_body(&mut out),
            Self::Scalar(message) => message.encode_body(&mut out),
            Self::Log(message) => message.encode_body(&mut out),
            Self::Stats(message) => message.encode_body(&mut out),
            Self::Ping(token) | Self::Pong(token) => put_u64(&mut out, *token),
            Self::Bye(reason) => out.push(*reason),
            Self::MissionRequest(id, body) | Self::MissionReply(id, body) => {
                encode_mission(*id, body, &mut out);
            }
        }
        out
    }

    /// # Errors
    /// 长度、取值或消息类型不合法时返回 [`io::ErrorKind::InvalidData`]。
    pub fn decode(kind: Kind, body: &[u8]) -> io::Result<Self> {
        let mut input = Input::new(body);
        let message = match kind {
            Kind::Hello => Self::Hello(Hello::decode_body(kind, &mut input)?),
            Kind::HelloAck => Self::HelloAck(HelloAck::decode_body(kind, &mut input)?),
            Kind::Imu => Self::Imu(Vec::<ImuMessage>::decode_body(kind, &mut input)?),
            Kind::FcAttitude => Self::FcAttitude(FcAttitudeMessage::decode_body(kind, &mut input)?),
            Kind::GrayLeft | Kind::GrayRight => {
                Self::Gray(Box::<GrayImageMessage>::decode_body(kind, &mut input)?)
            }
            Kind::Depth => Self::Depth(Box::<DepthImageMessage>::decode_body(kind, &mut input)?),
            Kind::ImageChunk => Self::ImageChunk(ImageChunk::decode_body(kind, &mut input)?),
            Kind::Airframe => Self::Airframe(AirframeMessage::decode_body(kind, &mut input)?),
            Kind::Sticks => Self::Sticks(SticksMessage::decode_body(kind, &mut input)?),
            Kind::Odometry => Self::Odometry(OdomMessage::decode_body(kind, &mut input)?),
            Kind::CorrectedOdometry => {
                Self::CorrectedOdometry(OdomMessage::decode_body(kind, &mut input)?)
            }
            Kind::VioAttitude => Self::VioAttitude(AttitudeMessage::decode_body(kind, &mut input)?),
            Kind::Command => Self::Command(CommandMessage::decode_body(kind, &mut input)?),
            Kind::Goal => Self::Goal(GoalMessage::decode_body(kind, &mut input)?),
            Kind::Reference => Self::Reference(ReferenceMessage::decode_body(kind, &mut input)?),
            Kind::VioPrediction => {
                Self::VioPrediction(VioPrediction::decode_body(kind, &mut input)?)
            }
            Kind::FcStatus => Self::FcStatus(FcStatusMessage::decode_body(kind, &mut input)?),
            Kind::PlannerStatus => {
                Self::PlannerStatus(PlannerStatusMessage::decode_body(kind, &mut input)?)
            }
            Kind::Navigation => Self::Navigation(NavigationMessage::decode_body(kind, &mut input)?),
            Kind::Viz => Self::Viz(Box::<VizMessage>::decode_body(kind, &mut input)?),
            Kind::Voxels => Self::Voxels(Box::<VoxelMessage>::decode_body(kind, &mut input)?),
            Kind::Scalar => Self::Scalar(ScalarMessage::decode_body(kind, &mut input)?),
            Kind::LandingTarget => {
                Self::LandingTarget(LandingTargetMessage::decode_body(kind, &mut input)?)
            }
            Kind::Activity => Self::Activity(ActivityMessage::decode_body(kind, &mut input)?),
            Kind::Log => Self::Log(LogMessage::decode_body(kind, &mut input)?),
            Kind::Stats => Self::Stats(Stats::decode_body(kind, &mut input)?),
            Kind::Ping => Self::Ping(input.u64()?),
            Kind::Pong => Self::Pong(input.u64()?),
            Kind::Bye => Self::Bye(input.u8()?),
            Kind::MissionRequest | Kind::MissionReply => {
                let (id, body) = decode_mission(&mut input)?;
                if kind == Kind::MissionRequest {
                    Self::MissionRequest(id, body)
                } else {
                    Self::MissionReply(id, body)
                }
            }
        };
        if input.remaining() != 0 {
            return Err(invalid("trailing bytes"));
        }
        Ok(message)
    }
}

/// 任务请求/应答载荷：相关性 ID + 序列化 JSON 体，两个方向共用布局。
fn encode_mission(id: u64, body: &[u8], out: &mut Output) {
    put_u64(out, id);
    out.extend_from_slice(body);
}

/// # Errors
/// 载荷为空或超过 [`MISSION_BODY_MAX`] 时返回 [`io::ErrorKind::InvalidData`]。
fn decode_mission(input: &mut Input<'_>) -> io::Result<(u64, Vec<u8>)> {
    let id = input.u64()?;
    let len = input.remaining();
    if !(1..=MISSION_BODY_MAX).contains(&len) {
        return Err(invalid("invalid mission frame size"));
    }
    Ok((id, input.bytes(len)?.to_vec()))
}

impl Wire for Hello {
    fn encode_body(&self, out: &mut Output) {
        put_u16(out, self.version);
        out.push(self.role);
        out.push(0);
        put_u64(out, self.session);
    }

    fn decode_body(_kind: Kind, input: &mut Input<'_>) -> io::Result<Self> {
        let version = input.u16()?;
        let role = input.u8()?;
        let _reserved = input.u8()?;
        Ok(Self {
            version,
            role,
            session: input.u64()?,
        })
    }
}

impl Wire for HelloAck {
    fn encode_body(&self, out: &mut Output) {
        put_u16(out, self.version);
        out.push(self.status);
        out.push(0);
        put_u64(out, self.board_session);
        put_f64(out, self.uptime_s);
    }

    fn decode_body(_kind: Kind, input: &mut Input<'_>) -> io::Result<Self> {
        let version = input.u16()?;
        let status = input.u8()?;
        let _reserved = input.u8()?;
        Ok(Self {
            version,
            status,
            board_session: input.u64()?,
            uptime_s: input.f64()?,
        })
    }
}

impl Wire for Vec<ImuMessage> {
    fn encode_body(&self, out: &mut Output) {
        put_u16(out, u16::try_from(self.len()).unwrap_or(0));
        put_u16(out, 0);
        for sample in self {
            put_f64(out, sample.timestamp);
            for value in [
                sample.angular_velocity_x,
                sample.angular_velocity_y,
                sample.angular_velocity_z,
                sample.linear_acceleration_x,
                sample.linear_acceleration_y,
                sample.linear_acceleration_z,
            ] {
                put_f64(out, value);
            }
        }
    }

    fn decode_body(_kind: Kind, input: &mut Input<'_>) -> io::Result<Self> {
        let count = usize::from(input.u16()?);
        let _reserved = input.u16()?;
        if count == 0 || count > MAX_IMU_BATCH {
            return Err(invalid("imu batch size"));
        }
        let mut samples = Vec::with_capacity(count);
        for _ in 0..count {
            let timestamp = input.f64()?;
            samples.push(ImuMessage {
                timestamp,
                angular_velocity_x: input.f64()?,
                angular_velocity_y: input.f64()?,
                angular_velocity_z: input.f64()?,
                linear_acceleration_x: input.f64()?,
                linear_acceleration_y: input.f64()?,
                linear_acceleration_z: input.f64()?,
            });
        }
        Ok(samples)
    }
}

impl Wire for Box<GrayImageMessage> {
    fn encode_body(&self, out: &mut Output) {
        put_u16(out, u16::try_from(self.width).unwrap_or(0));
        put_u16(out, u16::try_from(self.height).unwrap_or(0));
        out.push(u8::try_from(self.sensor_id).unwrap_or(0));
        out.push(0);
        put_f64(out, self.timestamp);
        out.extend_from_slice(&self.data);
    }

    fn decode_body(kind: Kind, input: &mut Input<'_>) -> io::Result<Self> {
        let width = input.u16()?;
        let height = input.u16()?;
        let sensor_id = i32::from(input.u8()?);
        let _reserved = input.u8()?;
        if usize::from(width) != IMAGE_WIDTH || usize::from(height) != IMAGE_HEIGHT {
            return Err(invalid("gray image size"));
        }
        if (sensor_id == 0) != (kind == Kind::GrayLeft) {
            return Err(invalid("gray image sensor id"));
        }
        let timestamp = input.f64()?;
        let data: [u8; IMAGE_SIZE] = input
            .bytes(IMAGE_SIZE)?
            .try_into()
            .map_err(|_| invalid("gray image payload"))?;
        Ok(Box::new(GrayImageMessage {
            timestamp,
            sensor_id,
            width: u32::from(width),
            height: u32::from(height),
            data,
        }))
    }
}

impl Wire for Box<DepthImageMessage> {
    fn encode_body(&self, out: &mut Output) {
        put_u16(out, u16::try_from(self.width).unwrap_or(0));
        put_u16(out, u16::try_from(self.height).unwrap_or(0));
        put_i32(out, self.sensor_id);
        put_f64(out, self.timestamp);
        for &value in &self.data {
            out.extend_from_slice(&value.to_le_bytes());
        }
    }

    fn decode_body(_kind: Kind, input: &mut Input<'_>) -> io::Result<Self> {
        let width = input.u16()?;
        let height = input.u16()?;
        let sensor_id = input.i32()?;
        if sensor_id != 0
            || usize::from(width) != IMAGE_WIDTH
            || usize::from(height) != IMAGE_HEIGHT
        {
            return Err(invalid("left depth dimensions/id"));
        }
        let timestamp = input.f64()?;
        let raw = input.bytes(IMAGE_SIZE * 4)?;
        let mut message = Box::new(DepthImageMessage {
            timestamp,
            sensor_id,
            width: u32::from(width),
            height: u32::from(height),
            ..DepthImageMessage::default()
        });
        for (index, slot) in message.data.iter_mut().enumerate() {
            let offset = index * 4;
            *slot = f32::from_le_bytes([
                raw[offset],
                raw[offset + 1],
                raw[offset + 2],
                raw[offset + 3],
            ]);
        }
        Ok(message)
    }
}

impl Wire for ImageChunk {
    fn encode_body(&self, out: &mut Output) {
        out.extend_from_slice(&self.header.encode());
        out.extend_from_slice(&self.data);
    }

    fn decode_body(_kind: Kind, input: &mut Input<'_>) -> io::Result<Self> {
        let len = input.remaining();
        let body = input.bytes(len)?;
        let header = ImageChunkHeader::decode(body)?;
        let data = body[IMAGE_CHUNK_HEADER_LEN..].to_vec();
        Ok(Self { header, data })
    }
}

impl Wire for AirframeMessage {
    fn encode_body(&self, out: &mut Output) {
        put_f64(out, self.timestamp);
        put_f64(out, self.mass);
        for value in [self.inertia_x, self.inertia_y, self.inertia_z] {
            put_f64(out, value);
        }
        put_f64(out, self.linear_drag);
        put_f64(out, self.angular_drag);
        for rotor in self.rotor_positions {
            for value in rotor {
                put_f64(out, value);
            }
        }
        for value in self.rotor_spins {
            put_f64(out, value);
        }
        put_f64(out, self.max_thrust_per_motor);
        put_f64(out, self.torque_coefficient);
    }

    fn decode_body(_kind: Kind, input: &mut Input<'_>) -> io::Result<Self> {
        let timestamp = input.f64()?;
        let mass = input.f64()?;
        let inertia_x = input.f64()?;
        let inertia_y = input.f64()?;
        let inertia_z = input.f64()?;
        let linear_drag = input.f64()?;
        let angular_drag = input.f64()?;
        let mut rotor_positions = [[0.0; 3]; 4];
        for rotor in &mut rotor_positions {
            for value in rotor {
                *value = input.f64()?;
            }
        }
        let mut rotor_spins = [0.0; 4];
        for value in &mut rotor_spins {
            *value = input.f64()?;
        }
        Ok(Self {
            timestamp,
            mass,
            inertia_x,
            inertia_y,
            inertia_z,
            linear_drag,
            angular_drag,
            rotor_positions,
            rotor_spins,
            max_thrust_per_motor: input.f64()?,
            torque_coefficient: input.f64()?,
        })
    }
}

impl Wire for SticksMessage {
    fn encode_body(&self, out: &mut Output) {
        put_f64(out, self.state_time);
        for value in self.channels {
            put_u16(out, value);
        }
    }

    fn decode_body(_kind: Kind, input: &mut Input<'_>) -> io::Result<Self> {
        let state_time = input.f64()?;
        let channels = [input.u16()?, input.u16()?, input.u16()?, input.u16()?];
        Ok(Self {
            state_time,
            channels,
        })
    }
}

/// 里程计与修正里程计共用同一布局。
impl Wire for OdomMessage {
    fn encode_body(&self, out: &mut Output) {
        put_f64(out, self.timestamp);
        for value in [
            self.position_x,
            self.position_y,
            self.position_z,
            self.velocity_x,
            self.velocity_y,
            self.velocity_z,
            self.quat_x,
            self.quat_y,
            self.quat_z,
            self.quat_w,
        ] {
            put_f64(out, value);
        }
        out.push(u8::from(self.is_initialized));
    }

    fn decode_body(_kind: Kind, input: &mut Input<'_>) -> io::Result<Self> {
        input.odom()
    }
}

impl Wire for FcAttitudeMessage {
    fn encode_body(&self, out: &mut Output) {
        put_f64(out, self.timestamp);
        put_f64(out, self.posterior_time);
        put_u64(out, self.session);
        put_u64(out, self.sequence);
        put_f64s(out, &self.quat_xyzw);
    }

    fn decode_body(_kind: Kind, input: &mut Input<'_>) -> io::Result<Self> {
        Ok(Self {
            timestamp: input.f64()?,
            posterior_time: input.f64()?,
            session: input.u64()?,
            sequence: input.u64()?,
            quat_xyzw: input.f64s()?,
        })
    }
}

impl Wire for AttitudeMessage {
    fn encode_body(&self, out: &mut Output) {
        put_f64(out, self.timestamp);
        put_f64(out, self.posterior_time);
        put_u64(out, self.session);
        for value in self.quat_xyzw {
            put_f64(out, value);
        }
        for value in self.angular_velocity {
            put_f64(out, value);
        }
        for value in self.gyro_bias {
            put_f64(out, value);
        }
        put_u32(out, self.stereo_landmarks);
    }

    fn decode_body(_kind: Kind, input: &mut Input<'_>) -> io::Result<Self> {
        let timestamp = input.f64()?;
        let posterior_time = input.f64()?;
        let session = input.u64()?;
        let mut quat_xyzw = [0.0; 4];
        for value in &mut quat_xyzw {
            *value = input.f64()?;
        }
        let mut angular_velocity = [0.0; 3];
        for value in &mut angular_velocity {
            *value = input.f64()?;
        }
        let mut gyro_bias = [0.0; 3];
        for value in &mut gyro_bias {
            *value = input.f64()?;
        }
        Ok(Self {
            timestamp,
            posterior_time,
            session,
            quat_xyzw,
            angular_velocity,
            gyro_bias,
            stereo_landmarks: input.u32()?,
        })
    }
}

impl Wire for CommandMessage {
    fn encode_body(&self, out: &mut Output) {
        put_f64(out, self.timestamp);
        out.push(self.kind);
        put_f64(out, self.altitude);
        put_u64(out, self.sequence);
    }

    fn decode_body(_kind: Kind, input: &mut Input<'_>) -> io::Result<Self> {
        let timestamp = input.f64()?;
        let kind = input.u8()?;
        Ok(Self {
            timestamp,
            kind,
            altitude: input.f64()?,
            sequence: input.u64()?,
        })
    }
}

impl Wire for GoalMessage {
    fn encode_body(&self, out: &mut Output) {
        put_f64(out, self.timestamp);
        put_f64(out, self.position_x);
        put_f64(out, self.position_y);
        put_f64(out, self.position_z);
        put_f64(out, self.yaw);
        put_u64(out, self.has_yaw);
        put_u64(out, self.arrival);
        put_f64s(out, &self.next_position);
    }

    fn decode_body(_kind: Kind, input: &mut Input<'_>) -> io::Result<Self> {
        Ok(Self {
            timestamp: input.f64()?,
            position_x: input.f64()?,
            position_y: input.f64()?,
            position_z: input.f64()?,
            yaw: input.f64()?,
            has_yaw: input.u64()?,
            arrival: input.u64()?,
            next_position: input.f64s()?,
        })
    }
}

impl Wire for ReferenceMessage {
    fn encode_body(&self, out: &mut Output) {
        for value in [
            self.timestamp,
            self.position_x,
            self.position_y,
            self.position_z,
            self.velocity_x,
            self.velocity_y,
            self.velocity_z,
            self.acceleration_x,
            self.acceleration_y,
            self.acceleration_z,
            self.yaw,
            self.yaw_dot,
        ] {
            put_f64(out, value);
        }
        for value in self
            .alignment_translation
            .into_iter()
            .chain(self.alignment_rotation)
        {
            put_f64(out, value);
        }
        put_u64(out, self.has_alignment);
        put_f64(out, self.goal_timestamp);
    }

    fn decode_body(_kind: Kind, input: &mut Input<'_>) -> io::Result<Self> {
        Ok(Self {
            timestamp: input.f64()?,
            position_x: input.f64()?,
            position_y: input.f64()?,
            position_z: input.f64()?,
            velocity_x: input.f64()?,
            velocity_y: input.f64()?,
            velocity_z: input.f64()?,
            acceleration_x: input.f64()?,
            acceleration_y: input.f64()?,
            acceleration_z: input.f64()?,
            yaw: input.f64()?,
            yaw_dot: input.f64()?,
            alignment_translation: [input.f64()?, input.f64()?, input.f64()?],
            alignment_rotation: [input.f64()?, input.f64()?, input.f64()?, input.f64()?],
            has_alignment: input.u64()?,
            goal_timestamp: input.f64()?,
        })
    }
}

impl Wire for PlannerStatusMessage {
    fn encode_body(&self, out: &mut Output) {
        put_f64(out, self.timestamp);
        put_f64(out, self.goal_timestamp);
        put_u64(out, self.finished);
        put_u64(out, self.passed);
    }

    fn decode_body(_kind: Kind, input: &mut Input<'_>) -> io::Result<Self> {
        Ok(Self {
            timestamp: input.f64()?,
            goal_timestamp: input.f64()?,
            finished: input.u64()?,
            passed: input.u64()?,
        })
    }
}

impl Wire for FcStatusMessage {
    fn encode_body(&self, out: &mut Output) {
        put_f64(out, self.timestamp);
        put_u64(out, self.sequence);
        out.push(self.mode);
        out.push(self.can_arm);
        out.push(self.can_disarm);
        put_f64(out, self.pad_command_timestamp);
        put_f64(out, self.tracked_odom_goal);
    }

    fn decode_body(_kind: Kind, input: &mut Input<'_>) -> io::Result<Self> {
        Ok(Self {
            timestamp: input.f64()?,
            sequence: input.u64()?,
            mode: input.u8()?,
            can_arm: input.u8()?,
            can_disarm: input.u8()?,
            pad_command_timestamp: input.f64()?,
            tracked_odom_goal: input.f64()?,
        })
    }
}

impl Wire for VioPrediction {
    fn encode_body(&self, out: &mut Output) {
        put_f64(out, self.timestamp);
        put_u64(out, self.sequence);
        put_f64s(out, &self.position);
        put_f64s(out, &self.quat_xyzw);
        put_f64s(out, &self.velocity);
        put_f64s(out, &self.angular_velocity);
        put_f64(out, self.posterior_age_s);
        out.push(self.has_attitude);
    }

    fn decode_body(_kind: Kind, input: &mut Input<'_>) -> io::Result<Self> {
        Ok(Self {
            timestamp: input.f64()?,
            sequence: input.u64()?,
            position: input.f64s()?,
            quat_xyzw: input.f64s()?,
            velocity: input.f64s()?,
            angular_velocity: input.f64s()?,
            posterior_age_s: input.f64()?,
            has_attitude: input.u8()?,
        })
    }
}

/// 导航消息以内联里程计开头，其后为原子对齐与地图元数据。
impl Wire for NavigationMessage {
    fn encode_body(&self, out: &mut Output) {
        self.odom.encode_body(out);
        put_f64s(out, &self.translation);
        put_f64s(out, &self.rotation);
        put_u64(out, self.revision);
        put_u64(out, self.external_map);
    }

    fn decode_body(_kind: Kind, input: &mut Input<'_>) -> io::Result<Self> {
        Ok(Self {
            odom: input.odom()?,
            translation: input.f64s()?,
            rotation: input.f64s()?,
            revision: input.u64()?,
            external_map: input.u64()?,
        })
    }
}

impl Wire for Box<VizMessage> {
    fn encode_body(&self, out: &mut Output) {
        put_u32(out, self.kind);
        put_u32(out, self.entity_len);
        out.extend_from_slice(&self.entity);
        put_f64(out, self.timestamp);
        put_u64(out, self.sequence);
        out.extend_from_slice(&self.color);
        put_f64s(out, &self.xyz);
        put_f64s(out, &self.quat_xyzw);
        put_u32(out, self.point_count);
        for point in &self.points[..(self.point_count as usize).min(POINTS_MAX)] {
            put_f64s(out, point);
        }
        put_u32(out, self.arrow_count);
        for (origin, vector) in self.arrow_origins[..(self.arrow_count as usize).min(ARROWS_MAX)]
            .iter()
            .zip(&self.arrow_vectors[..(self.arrow_count as usize).min(ARROWS_MAX)])
        {
            put_f64s(out, origin);
            put_f64s(out, vector);
        }
        put_u32(out, self.scalar_count);
        put_f64s(
            out,
            &self.scalars[..(self.scalar_count as usize).min(SCALARS_MAX)],
        );
        put_u32(out, self.bin_count);
        for value in &self.bins[..(self.bin_count as usize).min(BINS_MAX)] {
            put_u64(out, *value);
        }
        put_i64(out, self.bin_start);
        put_i64(out, self.bin_width);
    }

    fn decode_body(_kind: Kind, input: &mut Input<'_>) -> io::Result<Self> {
        let mut message = Box::<VizMessage>::default();
        message.kind = input.u32()?;
        message.entity_len = input.count(ENTITY_MAX)?;
        message.entity.copy_from_slice(input.bytes(ENTITY_MAX)?);
        message.timestamp = input.f64()?;
        message.sequence = input.u64()?;
        message.color.copy_from_slice(input.bytes(3)?);
        message.xyz = input.f64s()?;
        message.quat_xyzw = input.f64s()?;
        message.point_count = input.count(POINTS_MAX)?;
        for point in &mut message.points[..message.point_count as usize] {
            *point = input.f64s()?;
        }
        message.arrow_count = input.count(ARROWS_MAX)?;
        for (origin, vector) in message.arrow_origins[..message.arrow_count as usize]
            .iter_mut()
            .zip(&mut message.arrow_vectors[..message.arrow_count as usize])
        {
            *origin = input.f64s()?;
            *vector = input.f64s()?;
        }
        message.scalar_count = input.count(SCALARS_MAX)?;
        for value in &mut message.scalars[..message.scalar_count as usize] {
            *value = input.f64()?;
        }
        message.bin_count = input.count(BINS_MAX)?;
        for value in &mut message.bins[..message.bin_count as usize] {
            *value = input.u64()?;
        }
        message.bin_start = input.i64()?;
        message.bin_width = input.i64()?;
        Ok(message)
    }
}

impl Wire for Box<VoxelMessage> {
    fn encode_body(&self, out: &mut Output) {
        put_u32(out, self.kind);
        put_u32(out, self.entity_len);
        out.extend_from_slice(&self.entity);
        put_f64(out, self.timestamp);
        put_u64(out, self.sequence);
        put_u32(out, self.chunk_index);
        put_u32(out, self.chunk_count);
        for value in self.voxel_size.into_iter().chain(self.voxel_origin) {
            out.extend_from_slice(&value.to_le_bytes());
        }
        put_u32(out, self.voxel_count);
        for index in &self.voxels[..(self.voxel_count as usize).min(VOXELS_MAX)] {
            for value in index {
                put_i32(out, *value);
            }
        }
    }

    fn decode_body(_kind: Kind, input: &mut Input<'_>) -> io::Result<Self> {
        let kind = input.u32()?;
        if !matches!(
            kind,
            viz_kind::VOXELS | viz_kind::VOXELS_ADD | viz_kind::VOXELS_REMOVE
        ) {
            return Err(invalid("voxel kind"));
        }
        let entity_len = input.count(ENTITY_MAX)?;
        let mut message = Box::new(VoxelMessage::base(kind, -1.0, ""));
        message.entity_len = entity_len;
        message.entity.copy_from_slice(input.bytes(ENTITY_MAX)?);
        message.timestamp = input.f64()?;
        message.sequence = input.u64()?;
        message.chunk_index = input.u32()?;
        message.chunk_count = input.u32()?;
        if message.chunk_count == 0 || message.chunk_index >= message.chunk_count {
            return Err(invalid("voxel chunk index"));
        }
        for value in message
            .voxel_size
            .iter_mut()
            .chain(&mut message.voxel_origin)
        {
            *value = f32::from_le_bytes(input.bytes(4)?.try_into().map_err(|_| invalid("f32"))?);
        }
        message.voxel_count = input.count(VOXELS_MAX)?;
        for index in &mut message.voxels[..message.voxel_count as usize] {
            for value in index {
                *value = input.i32()?;
            }
        }
        Ok(message)
    }
}

impl Wire for ScalarMessage {
    fn encode_body(&self, out: &mut Output) {
        put_u32(out, self.kind);
        put_u32(out, self.entity_len);
        put_f64(out, self.timestamp);
        out.extend_from_slice(&self.entity);
        for value in self.scalars {
            put_f64(out, value);
        }
        put_u32(out, self.scalar_count);
        put_u64(out, self.sequence);
    }

    fn decode_body(_kind: Kind, input: &mut Input<'_>) -> io::Result<Self> {
        let message_kind = input.u32()?;
        let entity_len = input.u32()?;
        if message_kind != viz_kind::SCALARS {
            return Err(invalid("scalar kind"));
        }
        let timestamp = input.f64()?;
        let entity_slice = input.bytes(ENTITY_MAX)?;
        let mut entity = [0_u8; ENTITY_MAX];
        entity.copy_from_slice(entity_slice);
        let mut scalars = [0.0; SCALARS_MAX];
        for value in &mut scalars {
            *value = input.f64()?;
        }
        let scalar_count = input.u32()?;
        let sequence = input.u64()?;
        if entity_len as usize > ENTITY_MAX {
            return Err(invalid("scalar entity length"));
        }
        if scalar_count as usize > SCALARS_MAX {
            return Err(invalid("scalar count"));
        }
        Ok(Self {
            kind: message_kind,
            entity_len,
            timestamp,
            entity,
            scalars,
            scalar_count,
            sequence,
        })
    }
}

impl Wire for LandingTargetMessage {
    fn encode_body(&self, out: &mut Output) {
        put_f64(out, self.timestamp);
        put_u64(out, self.session);
        for value in self.position {
            put_f64(out, value);
        }
        put_f64(out, self.reprojection_px);
        put_f64(out, self.confidence);
        put_u32(out, self.team);
        put_u32(out, self.valid);
        put_u32(out, self.h_pose_valid);
        put_f64s(out, &self.body_from_h_translation);
        put_f64s(out, &self.body_from_h_xyzw);
        put_f64(out, self.h_pose_reprojection_px);
    }

    fn decode_body(_kind: Kind, input: &mut Input<'_>) -> io::Result<Self> {
        let timestamp = input.f64()?;
        let session = input.u64()?;
        let position = [input.f64()?, input.f64()?, input.f64()?];
        let reprojection_px = input.f64()?;
        let confidence = input.f64()?;
        let team = input.u32()?;
        let valid = input.u32()?;
        let h_pose_valid = input.u32()?;
        if team > 1 || valid > 1 || h_pose_valid > 1 {
            return Err(invalid("landing target flags"));
        }
        Ok(Self {
            h_pose_valid,
            body_from_h_translation: input.f64s()?,
            body_from_h_xyzw: input.f64s()?,
            h_pose_reprojection_px: input.f64()?,
            timestamp,
            session,
            position,
            reprojection_px,
            confidence,
            team,
            valid,
        })
    }
}

impl Wire for ActivityMessage {
    fn encode_body(&self, out: &mut Output) {
        put_f64(out, self.timestamp);
        put_u64(out, self.owner);
        put_u64(out, self.sequence);
        put_u32(out, self.mask);
        put_u32(out, self.lease_ms);
    }

    fn decode_body(_kind: Kind, input: &mut Input<'_>) -> io::Result<Self> {
        let message = Self {
            timestamp: input.f64()?,
            owner: input.u64()?,
            sequence: input.u64()?,
            mask: input.u32()?,
            lease_ms: input.u32()?,
        };
        if !message.valid() {
            return Err(invalid("activity lease"));
        }
        Ok(message)
    }
}

impl Wire for LogMessage {
    fn encode_body(&self, out: &mut Output) {
        out.push(self.log_level);
        out.push(self.tag_len);
        put_u16(out, self.reserved[0].into());
        put_u32(out, self.text_len);
        put_f64(out, self.sim_time);
        out.extend_from_slice(&self.tag);
        out.extend_from_slice(&self.text);
        put_i64(out, self.wall_secs);
        put_u32(out, self.wall_nanos);
        put_u64(out, self.trace_id_hi);
        put_u64(out, self.trace_id_lo);
        put_u64(out, self.sequence);
        put_u64(out, self.dropped_records);
    }

    fn decode_body(_kind: Kind, input: &mut Input<'_>) -> io::Result<Self> {
        let log_level = input.u8()?;
        let tag_len = input.u8()?;
        let _reserved = input.u16()?;
        let text_len = input.u32()?;
        if text_len as usize > TEXT_MAX || tag_len as usize > TAG_MAX {
            return Err(invalid("log text length"));
        }
        let sim_time = input.f64()?;
        let mut tag = [0_u8; TAG_MAX];
        tag.copy_from_slice(input.bytes(TAG_MAX)?);
        let mut text = [0_u8; TEXT_MAX];
        text.copy_from_slice(input.bytes(TEXT_MAX)?);
        Ok(Self {
            log_level,
            tag_len,
            reserved: [0; 2],
            text_len,
            tag,
            text,
            sim_time,
            wall_secs: input.i64()?,
            wall_nanos: input.u32()?,
            trace_id_hi: input.u64()?,
            trace_id_lo: input.u64()?,
            sequence: input.u64()?,
            dropped_records: input.u64()?,
        })
    }
}

impl Wire for Stats {
    fn encode_body(&self, out: &mut Output) {
        put_u64(out, self.sensor_messages);
        put_u64(out, self.command_messages);
        put_u64(out, self.control_messages);
        put_u64(out, self.telemetry_messages);
        put_u64(out, self.dropped_images);
        put_f64(out, self.imu_gap_seconds);
        put_u32(out, self.uplink_backlog);
        put_f64(out, self.since_host_data_s);
        put_u64(out, self.uplink_errors);
    }

    fn decode_body(_kind: Kind, input: &mut Input<'_>) -> io::Result<Self> {
        Ok(Self {
            sensor_messages: input.u64()?,
            command_messages: input.u64()?,
            control_messages: input.u64()?,
            telemetry_messages: input.u64()?,
            dropped_images: input.u64()?,
            imu_gap_seconds: input.f64()?,
            uplink_backlog: input.u32()?,
            since_host_data_s: input.f64()?,
            uplink_errors: input.u64()?,
        })
    }
}

#[must_use]
pub fn encode_header(header: &Header) -> [u8; HEADER_LEN] {
    let mut out = [0_u8; HEADER_LEN];
    out[0..4].copy_from_slice(&MAGIC);
    out[4..6].copy_from_slice(&VERSION.to_le_bytes());
    out[6..8].copy_from_slice(&header.kind.id().to_le_bytes());
    out[8..10].copy_from_slice(&0_u16.to_le_bytes());
    out[10..12].copy_from_slice(&u16::try_from(HEADER_LEN).unwrap_or(0).to_le_bytes());
    out[12..20].copy_from_slice(&header.session.to_le_bytes());
    out[20..28].copy_from_slice(&header.seq.to_le_bytes());
    out[28..36].copy_from_slice(&header.capture_time.to_le_bytes());
    out[36..38].copy_from_slice(&header.fragment_index.to_le_bytes());
    out[38..40].copy_from_slice(&header.fragment_count.to_le_bytes());
    out[40..44].copy_from_slice(&0_u32.to_le_bytes());
    out[44..48].copy_from_slice(&header.payload_len.to_le_bytes());
    out
}

/// # Errors
/// 魔数、版本、长度或消息类型非法时返回 [`io::ErrorKind::InvalidData`]。
pub fn decode_header(raw: &[u8; HEADER_LEN]) -> io::Result<Header> {
    if raw[0..4] != MAGIC {
        return Err(invalid("frame magic"));
    }
    let version = u16::from_le_bytes([raw[4], raw[5]]);
    if version != VERSION {
        return Err(io::Error::new(
            io::ErrorKind::InvalidData,
            format!("frame version {version}; expected {VERSION}; rebuild and deploy both peers"),
        ));
    }
    let kind =
        Kind::from_id(u16::from_le_bytes([raw[6], raw[7]])).ok_or_else(|| invalid("frame kind"))?;
    let header_len = usize::from(u16::from_le_bytes([raw[10], raw[11]]));
    if header_len != HEADER_LEN {
        return Err(invalid("frame header length"));
    }
    let payload_len = u32::from_le_bytes([raw[44], raw[45], raw[46], raw[47]]);
    if payload_len as usize > MAX_FRAGMENT {
        return Err(invalid("frame payload length"));
    }
    let header = Header {
        kind,
        session: u64::from_le_bytes(raw[12..20].try_into().map_err(|_| invalid("session"))?),
        seq: u64::from_le_bytes(raw[20..28].try_into().map_err(|_| invalid("seq"))?),
        capture_time: f64::from_le_bytes(raw[28..36].try_into().map_err(|_| invalid("time"))?),
        fragment_index: u16::from_le_bytes([raw[36], raw[37]]),
        fragment_count: u16::from_le_bytes([raw[38], raw[39]]),
        payload_len,
    };
    if header.fragment_count == 0 || header.fragment_index >= header.fragment_count {
        return Err(invalid("frame fragment index"));
    }
    Ok(header)
}

fn invalid(what: &'static str) -> io::Error {
    io::Error::new(io::ErrorKind::InvalidData, what)
}

struct Input<'a> {
    data: &'a [u8],
    offset: usize,
}

impl<'a> Input<'a> {
    const fn new(data: &'a [u8]) -> Self {
        Self { data, offset: 0 }
    }

    fn remaining(&self) -> usize {
        self.data.len().saturating_sub(self.offset)
    }

    fn bytes(&mut self, len: usize) -> io::Result<&'a [u8]> {
        let end = self
            .offset
            .checked_add(len)
            .ok_or_else(|| invalid("length overflow"))?;
        let slice = self
            .data
            .get(self.offset..end)
            .ok_or_else(|| invalid("truncated body"))?;
        self.offset = end;
        Ok(slice)
    }

    fn u8(&mut self) -> io::Result<u8> {
        Ok(self.bytes(1)?[0])
    }

    fn u16(&mut self) -> io::Result<u16> {
        Ok(u16::from_le_bytes(
            self.bytes(2)?.try_into().map_err(|_| invalid("u16"))?,
        ))
    }

    fn u32(&mut self) -> io::Result<u32> {
        Ok(u32::from_le_bytes(
            self.bytes(4)?.try_into().map_err(|_| invalid("u32"))?,
        ))
    }

    fn i32(&mut self) -> io::Result<i32> {
        Ok(i32::from_le_bytes(
            self.bytes(4)?.try_into().map_err(|_| invalid("i32"))?,
        ))
    }

    fn u64(&mut self) -> io::Result<u64> {
        Ok(u64::from_le_bytes(
            self.bytes(8)?.try_into().map_err(|_| invalid("u64"))?,
        ))
    }

    fn i64(&mut self) -> io::Result<i64> {
        Ok(i64::from_le_bytes(
            self.bytes(8)?.try_into().map_err(|_| invalid("i64"))?,
        ))
    }

    fn f64(&mut self) -> io::Result<f64> {
        Ok(f64::from_le_bytes(
            self.bytes(8)?.try_into().map_err(|_| invalid("f64"))?,
        ))
    }

    fn f64s<const N: usize>(&mut self) -> io::Result<[f64; N]> {
        let mut values = [0.; N];
        for value in &mut values {
            *value = self.f64()?;
        }
        Ok(values)
    }

    fn count(&mut self, maximum: usize) -> io::Result<u32> {
        let count = self.u32()?;
        if count as usize > maximum {
            return Err(invalid("diagnostic count exceeds budget"));
        }
        Ok(count)
    }

    fn odom(&mut self) -> io::Result<OdomMessage> {
        Ok(OdomMessage {
            timestamp: self.f64()?,
            position_x: self.f64()?,
            position_y: self.f64()?,
            position_z: self.f64()?,
            velocity_x: self.f64()?,
            velocity_y: self.f64()?,
            velocity_z: self.f64()?,
            quat_x: self.f64()?,
            quat_y: self.f64()?,
            quat_z: self.f64()?,
            quat_w: self.f64()?,
            is_initialized: self.u8()? != 0,
        })
    }
}

fn put_f64s(out: &mut Vec<u8>, values: &[f64]) {
    for value in values {
        put_f64(out, *value);
    }
}

fn put_u16(out: &mut Vec<u8>, value: u16) {
    out.extend_from_slice(&value.to_le_bytes());
}

fn put_u32(out: &mut Vec<u8>, value: u32) {
    out.extend_from_slice(&value.to_le_bytes());
}

fn put_i32(out: &mut Vec<u8>, value: i32) {
    out.extend_from_slice(&value.to_le_bytes());
}

fn put_u64(out: &mut Vec<u8>, value: u64) {
    out.extend_from_slice(&value.to_le_bytes());
}

fn put_i64(out: &mut Vec<u8>, value: i64) {
    out.extend_from_slice(&value.to_le_bytes());
}

fn put_f64(out: &mut Vec<u8>, value: f64) {
    out.extend_from_slice(&value.to_le_bytes());
}

#[cfg(test)]
mod visualization_tests {
    use super::*;
    use crate::frame::{FrameReader, FrameWriter};

    fn roundtrip(message: &Message) {
        assert_eq!(message.kind().link(), Link::Actuator);
        let mut writer = FrameWriter::new(Vec::new());
        writer.write_message(message).unwrap();
        let bytes = writer.into_inner();
        let frame = FrameReader::new(bytes.as_slice()).read_frame().unwrap();
        assert_eq!(&frame.message, message);
        assert_eq!(frame.header.capture_time, message.capture_time());
        let body = message.encode();
        assert!(Message::decode(message.kind(), &body[..body.len() - 1]).is_err());
    }

    #[test]
    fn navigation_keeps_atomic_alignment_and_session_metadata() {
        roundtrip(&Message::Navigation(NavigationMessage {
            odom: OdomMessage {
                timestamp: 7.25,
                position_x: 12.,
                quat_w: 1.,
                is_initialized: true,
                ..OdomMessage::default()
            },
            translation: [2., 3., 4.],
            rotation: [0., 0., 0.6, 0.8],
            revision: 42,
            external_map: 1,
        }));
    }

    #[test]
    fn landing_target_roundtrip_keeps_session_quality_and_position() {
        roundtrip(&Message::LandingTarget(LandingTargetMessage {
            h_pose_valid: 1,
            body_from_h_translation: [0.2, -0.1, -0.9],
            body_from_h_xyzw: [0., 0., 0.6, 0.8],
            h_pose_reprojection_px: 0.4,
            timestamp: 8.,
            session: 42,
            position: [0.1, -0.2, 0.3],
            reprojection_px: 0.7,
            confidence: 0.91,
            team: 1,
            valid: 1,
        }));
    }

    #[test]
    fn spatial_diagnostics_keep_every_active_field_at_capacity() {
        for kind in [
            viz_kind::POSE,
            viz_kind::LINE_STRIP,
            viz_kind::ARROWS,
            viz_kind::KEYPOINTS_2D,
            viz_kind::BAR_CHART,
            viz_kind::CLEAR,
        ] {
            let mut message = Box::new(VizMessage::base(kind, 3.5, "plan/drone"));
            message.sequence = 923;
            message.color = [19, 83, 254];
            message.xyz = [1., 2., 3.];
            message.quat_xyzw = [0., 0., 0.6, 0.8];
            message.point_count = POINTS_MAX as u32;
            message.points.fill([17., -23., 42.]);
            message.arrow_count = ARROWS_MAX as u32;
            message.arrow_origins.fill([1., 2., 3.]);
            message.arrow_vectors.fill([-4., 5., -6.]);
            message.scalar_count = SCALARS_MAX as u32;
            message.scalars = [4., 5., 6., 7.];
            message.bin_count = BINS_MAX as u32;
            message.bins.fill(u64::MAX);
            message.bin_start = -23;
            message.bin_width = 17;
            roundtrip(&Message::Viz(message));
        }
        assert!(Message::Viz(Box::<VizMessage>::default()).encode().len() < 256);
    }

    #[test]
    fn voxel_chunks_keep_indices_geometry_and_order_at_capacity() {
        for kind in [
            viz_kind::VOXELS,
            viz_kind::VOXELS_ADD,
            viz_kind::VOXELS_REMOVE,
        ] {
            let mut message = Box::new(VoxelMessage::base(kind, 23.7, "plan/collision"));
            message.sequence = 123;
            message.chunk_index = 2;
            message.chunk_count = 3;
            message.voxel_size = [0.1, 0.2, 0.3];
            message.voxel_origin = [-13., 7., 9.];
            message.voxel_count = VOXELS_MAX as u32;
            message.voxels.fill([i32::MIN, 123, i32::MAX]);
            assert_eq!(Message::Voxels(message.clone()).encode().len(), 196_732);
            roundtrip(&Message::Voxels(message));
        }
    }

    #[test]
    fn diagnostic_decoders_reject_counts_beyond_ipc_budgets() {
        let mut geometry = Box::<VizMessage>::default();
        geometry.point_count = POINTS_MAX as u32 + 1;
        assert!(Message::decode(Kind::Viz, &Message::Viz(geometry).encode()).is_err());
        let mut voxels = Box::new(VoxelMessage::base(viz_kind::VOXELS, 1., "plan/collision"));
        voxels.voxel_count = VOXELS_MAX as u32 + 1;
        assert!(Message::decode(Kind::Voxels, &Message::Voxels(voxels).encode()).is_err());
    }
}

#[cfg(test)]
mod image_chunk_tests {
    use super::*;

    fn message(sensor_id: u8, chunk_index: u16, chunk_count: u16, len: usize) -> Message {
        Message::ImageChunk(ImageChunk {
            header: ImageChunkHeader {
                timestamp: 1.0,
                sensor_id,
                image_id: 42,
                chunk_index,
                chunk_count,
            },
            data: vec![7; len],
        })
    }

    #[test]
    fn typed_image_chunks_roundtrip_at_gray_and_depth_boundaries() {
        for sensor in 0..=3 {
            let size = if sensor == 3 {
                DOWN_SIZE
            } else {
                IMAGE_SIZE * if sensor == 2 { 4 } else { 1 }
            };
            let chunks = size.div_ceil(IMAGE_CHUNK_DATA_MAX) as u16;
            for index in 0..chunks {
                let len =
                    (size - usize::from(index) * IMAGE_CHUNK_DATA_MAX).min(IMAGE_CHUNK_DATA_MAX);
                let original = message(sensor, index, chunks, len);
                assert_eq!(
                    Message::decode(Kind::ImageChunk, &original.encode()).unwrap(),
                    original
                );
            }
        }
    }

    #[test]
    fn raw_image_chunk_decoder_enforces_reassembly_memory_bounds() {
        for sensor in 0..=3 {
            let size = if sensor == 3 {
                DOWN_SIZE
            } else {
                IMAGE_SIZE * if sensor == 2 { 4 } else { 1 }
            };
            let chunks = size.div_ceil(IMAGE_CHUNK_DATA_MAX) as u16;
            for (count, len) in [
                (u16::MAX, 1),
                (chunks + 1, 1),
                (chunks, IMAGE_CHUNK_DATA_MAX + 1),
            ] {
                let body = message(sensor, 0, count, len).encode();
                assert!(
                    ImageChunkHeader::decode(&body).is_err(),
                    "sensor={sensor} count={count} len={len}"
                );
                assert!(Message::decode(Kind::ImageChunk, &body).is_err());
            }
            let valid = message(sensor, 0, chunks, IMAGE_CHUNK_DATA_MAX).encode();
            assert!(ImageChunkHeader::decode(&valid).is_ok());
        }
    }

    #[test]
    fn depth_chunks_preserve_whole_float_pixels() {
        let chunks = (IMAGE_SIZE * 4).div_ceil(IMAGE_CHUNK_DATA_MAX) as u16;
        let malformed = message(2, 0, chunks, IMAGE_CHUNK_DATA_MAX - 1).encode();
        assert!(ImageChunkHeader::decode(&malformed).is_err());
        assert!(Message::decode(Kind::ImageChunk, &malformed).is_err());
        let valid = message(2, 0, chunks, IMAGE_CHUNK_DATA_MAX).encode();
        assert!(ImageChunkHeader::decode(&valid).is_ok());
    }
}
