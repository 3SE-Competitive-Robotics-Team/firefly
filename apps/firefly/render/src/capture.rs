//! 纹理拷贝在图像绘制之后、窗口呈现之前，与绘制共用 GPU 队列。
//! 回读缓冲组全部占用时保留请求，下帧重试。

use std::collections::VecDeque;
use std::sync::atomic::{AtomicU32, AtomicU64, Ordering};
use std::sync::{Arc, Mutex};
use std::time::Instant;

use bevy::image::Image;
use bevy::prelude::*;
use bevy::render::Extract;
use bevy::render::GpuResourceAppExt;
use bevy::render::extract_component::ExtractComponentPlugin;
use bevy::render::render_asset::RenderAssets;
use bevy::render::render_resource::{
    Buffer, BufferDescriptor, BufferUsages, CommandEncoderDescriptor, Extent3d, MapMode, Origin3d,
    PollType, TexelCopyBufferInfo, TexelCopyBufferLayout, TexelCopyTextureInfo, TextureAspect,
};
use bevy::render::renderer::{RenderDevice, RenderGraph, RenderGraphSystems, RenderQueue};
use bevy::render::texture::GpuImage;
use bevy::render::view::ViewDepthStencilTexture;
use firefly_pubsub::camera::{DOWN_SIZE, IMAGE_HEIGHT, IMAGE_WIDTH};
use firefly_pubsub::trace::TraceContext;

use crate::buffer::{BufferPool, PooledBuffer};
use crate::grayscale::GrayPackPipeline;
use crate::rig::Eye;

pub const FRAME_BYTES: usize = 4 * IMAGE_WIDTH * IMAGE_HEIGHT;
pub const GRAY_BYTES: usize = IMAGE_WIDTH * IMAGE_HEIGHT;
/// 拷贝行距（字节，256 对齐，无填充）。
pub const BYTES_PER_ROW: u32 = 4 * IMAGE_WIDTH as u32;
/// 回读缓冲组数：双缓冲，允许上一拍在途时发起下一拍。
pub const CAPTURE_SETS: usize = 2;

#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum SensorKind {
    Left,
    Right,
    Depth,
    Down,
}

/// 同一拍的墙钟阶段边界；只用于延迟诊断，不参与传感器时间戳。
#[derive(Clone, Copy, Debug)]
pub struct CaptureTiming {
    pub issued: Instant,
    pub submitted: Instant,
    pub readback: Instant,
    pub assembled: Instant,
    pub started: Instant,
    pub processed: Instant,
}

impl Default for CaptureTiming {
    fn default() -> Self {
        let now = Instant::now();
        Self {
            issued: now,
            submitted: now,
            readback: now,
            assembled: now,
            started: now,
            processed: now,
        }
    }
}

/// 回读请求（主世界→渲染世界，`seq` 关联本拍全部回复与位姿时间戳）。
#[derive(Clone, Copy, Debug)]
pub struct CaptureRequest {
    pub seq: u64,
    pub timing: CaptureTiming,
    /// 位姿时间戳（秒，发布时原样透传）。
    pub stamp: f64,
    /// 上游 trace 上下文（发布时续接）。
    pub trace: TraceContext,
    pub left: AssetId<Image>,
    pub right: AssetId<Image>,
    pub down: Option<AssetId<Image>>,
    pub labels: bool,
}

#[derive(Debug)]
pub struct CapturedFrame {
    pub seq: u64,
    pub timing: CaptureTiming,
    pub down_requested: bool,
    pub labels: bool,
    pub kind: SensorKind,
    pub stamp: f64,
    pub trace: TraceContext,
    /// 紧凑像素（灰度 u8 / 深度小端 f32，行主序无填充）。
    pub bytes: PooledBuffer,
}

/// 单份回读结果；失败序号用于立即释放该拍的其余片段。
#[derive(Debug)]
pub enum CaptureReply {
    Frame(CapturedFrame),
    Failed(u64),
}

/// 跨世界回读通道（主世界与渲染世界各持同一 `Arc`）。
#[derive(Resource, Clone, Default)]
pub struct CaptureHub {
    pub inner: Arc<HubInner>,
}

#[derive(Debug, Default)]
pub struct HubInner {
    /// 待执行请求；主世界保持对应相机姿态，直到渲染世界确认拷贝。
    pub request: Mutex<Option<CaptureRequest>>,
    pub done: Mutex<VecDeque<CaptureReply>>,
    /// 在途缓冲组数（`0..=CAPTURE_SETS`；组内回复（2–4 份）全部完成后递减）。
    pub inflight_sets: AtomicU32,
    /// 最近一次被渲染世界**取走**（提交拷贝）的请求序号；主世界据此收起
    /// 传感器相机（单调持久值，不受帧率/时序影响，见 `link::poll_pose`）。
    pub taken_seq: AtomicU64,
}

impl CaptureHub {
    pub fn request(&self, req: CaptureRequest) {
        *self.inner.request.lock().expect("hub poisoned") = Some(req);
    }

    pub fn drain(&self) -> Vec<CaptureReply> {
        self.inner
            .done
            .lock()
            .expect("hub poisoned")
            .drain(..)
            .collect()
    }

    pub fn has_pending(&self) -> bool {
        self.inner.request.lock().expect("hub poisoned").is_some()
    }

    pub fn can_issue(&self) -> bool {
        (self.inner.inflight_sets.load(Ordering::SeqCst) as usize) < CAPTURE_SETS
    }

    pub fn taken_seq(&self) -> u64 {
        self.inner.taken_seq.load(Ordering::SeqCst)
    }
}

/// 与相机变换在同一 `ExtractSchedule` 取得的请求快照。
/// 渲染线程不得直接消费共享槽中新一轮主世界写入的请求。
#[derive(Resource, Default)]
struct ExtractedRequest(Option<CaptureRequest>);

#[allow(clippy::needless_pass_by_value)]
fn extract_request(hub: Extract<Res<CaptureHub>>, mut request: ResMut<ExtractedRequest>) {
    request.0 = *hub.inner.request.lock().expect("hub poisoned");
}

/// 单组回读暂存（左、右目必选，离线深度标签与下视按需；回调内 `unmap` 后归还）。
struct CaptureSet {
    /// 灰度 GPU 打包目标（不可映射，供 compute 写入）。
    left_packed: Buffer,
    right_packed: Buffer,
    down_packed: Buffer,
    down: Buffer,
    left: Buffer,
    right: Buffer,
    depth: Buffer,
    /// 在途回复数（2–4 → 0）；0 表示本组空闲，可再取一拍。
    pending: Arc<AtomicU32>,
}

/// 回读暂存缓冲组池（`init_gpu_resource` 创建，设备丢失时重建）。
#[derive(Resource)]
struct CaptureBuffers {
    sets: [CaptureSet; CAPTURE_SETS],
    left: BufferPool,
    right: BufferPool,
    depth: BufferPool,
    down: BufferPool,
}

impl FromWorld for CaptureBuffers {
    fn from_world(world: &mut World) -> Self {
        let device = world.resource::<RenderDevice>();
        let desc = BufferDescriptor {
            label: Some("sensor-capture"),
            size: FRAME_BYTES as u64,
            usage: BufferUsages::COPY_DST | BufferUsages::MAP_READ,
            mapped_at_creation: false,
        };
        let sets = std::array::from_fn(|_| CaptureSet {
            down_packed: device.create_buffer(&BufferDescriptor {
                size: DOWN_SIZE as u64,
                usage: BufferUsages::STORAGE | BufferUsages::COPY_SRC,
                ..desc
            }),
            down: device.create_buffer(&BufferDescriptor {
                size: DOWN_SIZE as u64,
                ..desc
            }),
            left_packed: device.create_buffer(&BufferDescriptor {
                size: GRAY_BYTES as u64,
                usage: BufferUsages::STORAGE | BufferUsages::COPY_SRC,
                ..desc
            }),
            right_packed: device.create_buffer(&BufferDescriptor {
                size: GRAY_BYTES as u64,
                usage: BufferUsages::STORAGE | BufferUsages::COPY_SRC,
                ..desc
            }),
            left: device.create_buffer(&BufferDescriptor {
                size: GRAY_BYTES as u64,
                ..desc
            }),
            right: device.create_buffer(&BufferDescriptor {
                size: GRAY_BYTES as u64,
                ..desc
            }),
            depth: device.create_buffer(&desc),
            pending: Arc::new(AtomicU32::new(0)),
        });
        // 在途两拍、待处理一拍与正在处理一拍分别持有自有 CPU 缓冲。
        Self {
            sets,
            left: BufferPool::new(CAPTURE_SETS + 2, GRAY_BYTES),
            right: BufferPool::new(CAPTURE_SETS + 2, GRAY_BYTES),
            depth: BufferPool::new(CAPTURE_SETS + 2, FRAME_BYTES),
            down: BufferPool::new(CAPTURE_SETS + 2, DOWN_SIZE),
        }
    }
}

/// 拷贝传感器纹理 → 空闲暂存组（绘制提交后同队列拷贝，映射回调异步回传）。
///
/// 请求在无空闲组或纹理未就绪时保留在共享槽：主世界据此保持相机激活、
/// 下帧重试（相机按需激活，见 `link::poll_pose`）。
#[allow(
    clippy::needless_pass_by_value,
    clippy::too_many_arguments,
    clippy::too_many_lines
)]
fn copy_sensors(
    hub: Res<CaptureHub>,
    mut extracted: ResMut<ExtractedRequest>,
    images: Res<RenderAssets<GpuImage>>,
    depth_cams: Query<(Entity, &Eye, &ViewDepthStencilTexture)>,
    buffers: Res<CaptureBuffers>,
    device: Res<RenderDevice>,
    queue: Res<RenderQueue>,
    gray: Res<GrayPackPipeline>,
) {
    if hub.inner.inflight_sets.load(Ordering::SeqCst) == 0 && !hub.has_pending() {
        return;
    }
    // 在途组需要逐帧轮询，即使没有新请求也须推进映射回调。
    if let Err(error) = device.poll(PollType::Poll) {
        log::warn!("传感器 GPU 回读轮询失败: {error}");
        return;
    }

    let Some(set) = buffers
        .sets
        .iter()
        .find(|set| set.pending.load(Ordering::SeqCst) == 0)
    else {
        return;
    };
    let Some(mut req) = extracted.0.take() else {
        return;
    };
    let Some(left) = images.get(req.left) else {
        log::debug!("左目 GPU 纹理尚未就绪，下帧重试");
        return;
    };
    let Some(right) = images.get(req.right) else {
        log::debug!("右目 GPU 纹理尚未就绪，下帧重试");
        return;
    };
    let down = req.down.and_then(|id| images.get(id));
    if req.down.is_some() && down.is_none() {
        return;
    }
    let labels = if req.labels {
        let Some((_, _, view)) = depth_cams.iter().find(|(_, eye, _)| **eye == Eye::Depth) else {
            return;
        };
        let Some(bytes) = buffers.depth.take() else {
            return;
        };
        Some((view.texture(), bytes))
    } else {
        None
    };
    let (Some(left_bytes), Some(right_bytes)) = (buffers.left.take(), buffers.right.take()) else {
        return;
    };
    let down_bytes = if down.is_some() {
        buffers.down.take()
    } else {
        None
    };
    if down.is_some() && down_bytes.is_none() {
        return;
    }
    set.pending.store(
        2 + u32::from(down.is_some()) + u32::from(labels.is_some()),
        Ordering::SeqCst,
    );
    hub.inner.inflight_sets.fetch_add(1, Ordering::SeqCst);
    let mut encoder = device.create_command_encoder(&CommandEncoderDescriptor {
        label: Some("sensor-capture"),
    });
    gray.encode(
        &device,
        &mut encoder,
        &left.texture_view,
        &set.left_packed,
        &set.left,
    );
    gray.encode(
        &device,
        &mut encoder,
        &right.texture_view,
        &set.right_packed,
        &set.right,
    );
    if let Some(down) = down {
        gray.encode(
            &device,
            &mut encoder,
            &down.texture_view,
            &set.down_packed,
            &set.down,
        );
    }
    if let Some((texture, _)) = &labels {
        encode_copy(&mut encoder, texture, &set.depth);
    }
    queue.submit(std::iter::once(encoder.finish()));
    req.timing.submitted = Instant::now();
    *hub.inner.request.lock().expect("hub poisoned") = None;
    hub.inner.taken_seq.store(req.seq, Ordering::SeqCst);
    // 映射必须在提交之后：提交校验要求被引用的缓冲处于 Idle，预映射
    // 即 `BufferStillMapped` 校验错误（默认错误策略直接退出进程）。
    map_for_readback(
        &set.left,
        "left",
        &hub,
        set.pending.clone(),
        SensorKind::Left,
        req,
        left_bytes,
    );
    map_for_readback(
        &set.right,
        "right",
        &hub,
        set.pending.clone(),
        SensorKind::Right,
        req,
        right_bytes,
    );
    if let Some((_, depth_bytes)) = labels {
        map_for_readback(
            &set.depth,
            "depth",
            &hub,
            set.pending.clone(),
            SensorKind::Depth,
            req,
            depth_bytes,
        );
    }
    if let Some(down_bytes) = down_bytes {
        map_for_readback(
            &set.down,
            "down",
            &hub,
            set.pending.clone(),
            SensorKind::Down,
            req,
            down_bytes,
        );
    }
}

/// 单份纹理拷贝编码（只编码不映射，映射见 `map_for_readback`）。
fn encode_copy(
    encoder: &mut bevy::render::render_resource::CommandEncoder,
    texture: &bevy::render::render_resource::Texture,
    buffer: &Buffer,
) {
    encoder.copy_texture_to_buffer(
        TexelCopyTextureInfo {
            texture: &**texture,
            mip_level: 0,
            origin: Origin3d::ZERO,
            aspect: TextureAspect::All,
        },
        TexelCopyBufferInfo {
            buffer,
            layout: TexelCopyBufferLayout {
                offset: 0,
                bytes_per_row: Some(BYTES_PER_ROW),
                rows_per_image: Some(IMAGE_HEIGHT as u32),
            },
        },
        Extent3d {
            width: IMAGE_WIDTH as u32,
            height: IMAGE_HEIGHT as u32,
            depth_or_array_layers: 1,
        },
    );
}

/// 暂存缓冲映射回传（提交后调用，回调内拷贝出字节即 `unmap` 归还缓冲组）。
#[allow(clippy::too_many_arguments)]
fn map_for_readback(
    buffer: &Buffer,
    label: &'static str,
    hub: &CaptureHub,
    pending: Arc<AtomicU32>,
    kind: SensorKind,
    req: CaptureRequest,
    mut bytes: PooledBuffer,
) {
    let hub = hub.inner.clone();
    let owned = buffer.clone();
    buffer.slice(..).map_async(MapMode::Read, move |result| {
        if let Err(e) = result {
            log::warn!("{label} 回读映射失败：{e:?}");
            hub.done
                .lock()
                .expect("hub poisoned")
                .push_back(CaptureReply::Failed(req.seq));
        } else {
            let copied = owned
                .slice(..)
                .get_mapped_range()
                .map(|view| bytes.copy_from_slice(&view));
            owned.unmap();
            match copied {
                Ok(()) => hub
                    .done
                    .lock()
                    .expect("hub poisoned")
                    .push_back(CaptureReply::Frame(CapturedFrame {
                        seq: req.seq,
                        down_requested: req.down.is_some(),
                        labels: req.labels,
                        timing: CaptureTiming {
                            readback: Instant::now(),
                            ..req.timing
                        },
                        kind,
                        stamp: req.stamp,
                        trace: req.trace,
                        bytes,
                    })),
                Err(error) => {
                    log::warn!("{label} 回读范围不可用：{error:?}");
                    hub.done
                        .lock()
                        .expect("hub poisoned")
                        .push_back(CaptureReply::Failed(req.seq));
                }
            }
        }
        if pending.fetch_sub(1, Ordering::SeqCst) == 1 {
            hub.inflight_sets.fetch_sub(1, Ordering::SeqCst);
        }
    });
}

pub struct CapturePlugin;

impl Plugin for CapturePlugin {
    fn build(&self, app: &mut App) {
        app.add_plugins(ExtractComponentPlugin::<Eye>::default());
        let hub = app.world().resource::<CaptureHub>().clone();
        let jobs = app
            .world()
            .resource::<crate::link::CapturePipeline>()
            .jobs
            .clone();
        let render_app = app.sub_app_mut(bevy::render::RenderApp);
        render_app
            .insert_resource(hub)
            .insert_resource(jobs)
            .init_resource::<crate::link::PendingFrames>()
            .init_resource::<ExtractedRequest>()
            .init_gpu_resource::<CaptureBuffers>()
            .init_gpu_resource::<GrayPackPipeline>()
            .add_systems(bevy::render::ExtractSchedule, extract_request)
            .add_systems(
                RenderGraph,
                (copy_sensors, crate::link::drain_captures)
                    .chain()
                    .in_set(RenderGraphSystems::Finish),
            );
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn extracted_frame_keeps_its_timestamp_across_main_world_updates() {
        let hub = CaptureHub::default();
        let request = CaptureRequest {
            seq: 1,
            timing: CaptureTiming::default(),
            stamp: 1.0,
            trace: TraceContext::default(),
            left: Handle::<Image>::default().id(),
            right: Handle::<Image>::default().id(),
            down: Some(Handle::<Image>::default().id()),
            labels: true,
        };
        hub.request(request);
        let mut frame = ExtractedRequest(*hub.inner.request.lock().unwrap());
        hub.request(CaptureRequest {
            seq: 2,
            stamp: 2.0,
            ..request
        });
        let captured = frame.0.take().unwrap();
        assert_eq!(captured.seq, 1);
        assert!((captured.stamp - 1.0).abs() < f64::EPSILON);
        assert_eq!(hub.inner.request.lock().unwrap().unwrap().seq, 2);
    }
}
