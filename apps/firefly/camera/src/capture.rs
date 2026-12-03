use firefly_error::{Error, ErrorKind, Result};
use std::path::Path;
use std::sync::atomic::{AtomicBool, Ordering};

use firefly_hal::pixel::FrameFormat;
use firefly_pubsub::camera::{
    CAMERA_DOWN_TOPIC, CAMERA_STEREO_TOPIC, DOWN_HEIGHT, DOWN_SENSOR_ID, DOWN_WIDTH,
    DownImagePublisher, IMAGE_HEIGHT, IMAGE_SIZE, IMAGE_WIDTH, STEREO_WIDTH, StereoImagePublisher,
};
use firefly_pubsub::camera::{CAMERA_RIG_TOPIC, CameraRig, CaptureSlots, FrameCadence};
use firefly_pubsub::node::create_node;
use firefly_pubsub::publish::Publisher;
use iceoryx2_bb_posix::clock::{ClockType, Time};
use iceoryx2_bb_posix::signal::{FetchableSignal, SignalGuard, SignalHandler};
use serde::Deserialize;
use v4l::buffer::Type;
use v4l::device::Device;
use v4l::io::traits::CaptureStream;
use v4l::prelude::MmapStream;
use v4l::video::Capture;
use v4l::{Format, FourCC};

/// 默认采集缓冲数；太少容易在调度抖动时丢帧。
const DEFAULT_BUFFERS: u32 = 4;
const STEREO_RATE_HZ: u32 = 30;

static RUNNING: AtomicBool = AtomicBool::new(true);

struct DownWorker(Option<std::thread::JoinHandle<Result<()>>>);
impl DownWorker {
    fn finish(mut self) -> Result<()> {
        if let Some(worker) = self.0.take() {
            worker
                .join()
                .map_err(|_| Error::new(ErrorKind::Internal, "down camera worker panicked"))?
        } else {
            Ok(())
        }
    }
}
impl Drop for DownWorker {
    fn drop(&mut self) {
        RUNNING.store(false, Ordering::Relaxed);
        if let Some(worker) = self.0.take() {
            let _ = worker.join();
        }
    }
}

fn start_down(source: &VideoSource) -> Result<DownWorker> {
    let source = source.clone();
    let (ready, started) = std::sync::mpsc::sync_channel(1);
    let worker = std::thread::spawn(move || {
        let result = (|| -> Result<()> {
            let node = create_node()?;
            let publisher = DownImagePublisher::open(&node, CAMERA_DOWN_TOPIC, None)?;
            let _ = ready.send(());
            let mut cadence = FrameCadence::default();
            capture_frames(&source, DOWN_WIDTH, DOWN_HEIGHT, |stamp, bytes, stride| {
                if cadence.admit(stamp, source.rate_hz) {
                    let step = source.format.bytes_per_pixel();
                    let pixels = bytes
                        .chunks(stride)
                        .take(DOWN_HEIGHT)
                        .flat_map(|row| row[..DOWN_WIDTH * step].iter().step_by(step).copied());
                    publisher.publish_pixels(stamp, DOWN_SENSOR_ID, pixels)?;
                }
                Ok(())
            })?;
            Ok(())
        })();
        match result {
            Ok(()) => Ok(()),
            Err(error) => {
                log::error!("down camera: {error}");
                RUNNING.store(false, Ordering::Relaxed);
                Err(error)
            }
        }
    });
    let guard = DownWorker(Some(worker));
    if started.recv().is_err() {
        guard.finish()?;
        return Err(Error::new(
            ErrorKind::Internal,
            "down camera exited before startup",
        ));
    }
    Ok(guard)
}

fn capture_frames(
    source: &VideoSource,
    width: usize,
    height: usize,
    mut on_frame: impl FnMut(f64, &[u8], usize) -> Result<()>,
) -> Result<()> {
    let rate = source.rate_hz;
    let device = Device::with_path(&source.device).map_err(|e| {
        Error::from(e)
            .with_operation("open camera")
            .with_context("device", &source.device)
    })?;
    let stride = configure(&device, source.format, width, height)
        .map_err(|error| error.with_context("device", &source.device))?;
    let row_bytes = width * source.format.bytes_per_pixel();
    let params = v4l::video::capture::Parameters::with_fps(rate);
    match device.set_params(&params) {
        Ok(actual) => log::info!(
            "{} {width}×{height} {:?}, requested {rate} FPS, driver interval {}",
            source.device,
            source.format,
            actual.interval
        ),
        Err(error) => log::warn!("{} frame interval unavailable: {error}", source.device),
    }
    let mut stream = MmapStream::with_buffers(&device, Type::VideoCapture, source.buffers)?;
    // UVC can pause for several hundred milliseconds after its first exposure.
    stream.set_timeout(std::time::Duration::from_secs(2));
    let mut last_stamp = f64::NEG_INFINITY;
    while RUNNING.load(Ordering::Relaxed) {
        let (bytes, metadata) = match stream.next() {
            Ok(frame) => frame,
            Err(_) if !RUNNING.load(Ordering::Relaxed) => break,
            // v4l 0.14 queues the previous buffer before dequeue. After an
            // interrupted dequeue the stream must be reopened with fresh buffers.
            Err(error) => {
                return Err(Error::from(error)
                    .with_operation("capture frame")
                    .with_context("device", &source.device));
            }
        };
        if metadata.flags.contains(v4l::buffer::Flags::ERROR) {
            continue;
        }
        if !metadata
            .flags
            .contains(v4l::buffer::Flags::TIMESTAMP_MONOTONIC)
        {
            return Err(Error::new(
                ErrorKind::Unsupported,
                "camera requires V4L2 CLOCK_MONOTONIC capture timestamps",
            ));
        }
        let stamp = metadata.timestamp.sec as f64 + metadata.timestamp.usec as f64 * 1e-6;
        let Some(bytes) = bytes.get(..metadata.bytesused as usize) else {
            continue;
        };
        if !stamp.is_finite()
            || stamp <= last_stamp
            || bytes.len() < (height - 1) * stride + row_bytes
        {
            continue;
        }
        last_stamp = stamp;
        on_frame(stamp, bytes, stride)?;
    }
    Ok(())
}

#[derive(Debug, Deserialize)]
struct Config {
    /// 图像宽度（像素）；必须与消息布局一致。
    #[serde(default = "default_width")]
    width: u32,
    /// 图像高度（像素）；必须与消息布局一致。
    #[serde(default = "default_height")]
    height: u32,
    #[serde(flatten)]
    inputs: StereoInputs,
    #[serde(default)]
    down: Option<VideoSource>,
}

#[derive(Debug, Deserialize)]
#[serde(untagged, deny_unknown_fields)]
enum StereoInputs {
    Packed { stereo: VideoSource },
    Separate { left: Source, right: Source },
}

#[derive(Clone, Debug, Deserialize)]
#[serde(deny_unknown_fields)]
struct Source {
    device: String,
    #[serde(default = "default_format")]
    format: FrameFormat,
    #[serde(default = "default_buffers")]
    buffers: u32,
}

/// 带采集时间戳的单节点输入。
#[derive(Clone, Debug, Deserialize)]
#[serde(deny_unknown_fields)]
struct VideoSource {
    device: String,
    #[serde(default = "default_format")]
    format: FrameFormat,
    #[serde(default = "default_buffers")]
    buffers: u32,
    #[serde(default = "default_down_rate")]
    rate_hz: u32,
}

const fn default_down_rate() -> u32 {
    15
}

const fn default_width() -> u32 {
    IMAGE_WIDTH as u32
}

const fn default_height() -> u32 {
    IMAGE_HEIGHT as u32
}

const fn default_buffers() -> u32 {
    DEFAULT_BUFFERS
}

const fn default_format() -> FrameFormat {
    FrameFormat::Grey
}

fn validate(config: &Config) -> firefly_error::Result<()> {
    let invalid = |message: String| {
        Err(firefly_error::Error::new(
            firefly_error::ErrorKind::InvalidArgument,
            message,
        ))
    };
    if config.width as usize != IMAGE_WIDTH || config.height as usize != IMAGE_HEIGHT {
        return invalid(format!(
            "相机分辨率必须是 {IMAGE_WIDTH}×{IMAGE_HEIGHT}（IPC 消息定长），配置为 {}×{}",
            config.width, config.height
        ));
    }
    if let StereoInputs::Separate { left, right } = &config.inputs {
        for (name, source) in [("left", left), ("right", right)] {
            if source.format == FrameFormat::Z16 {
                return invalid(format!("{name} 是灰度相机，不能配置 z16"));
            }
            if source.buffers == 0 {
                return invalid(format!("{name} 的 buffers 必须为正"));
            }
        }
    }
    if let StereoInputs::Packed { stereo } = &config.inputs
        && (stereo.format != FrameFormat::Yuyv
            || stereo.device.is_empty()
            || stereo.buffers == 0
            || stereo.rate_hz != STEREO_RATE_HZ)
    {
        return invalid("packed stereo requires a YUYV device, capture buffers and 30 Hz".into());
    }
    if let Some(source) = &config.down
        && (source.format == FrameFormat::Z16
            || source.buffers == 0
            || source.device.is_empty()
            || !matches!(source.rate_hz, 15 | 30))
    {
        return invalid("invalid OV2640 down source".into());
    }
    Ok(())
}

/// 采集主循环。左右目共用一次发布，下视由独立线程采集。
pub fn run(config_path: &Path) -> Result<()> {
    let config: Config =
        firefly_config::startup(config_path, firefly_observability::init, validate)?;

    let _signal_guard: SignalGuard = SignalHandler::register_multiple_signals(
        &vec![FetchableSignal::Interrupt, FetchableSignal::Terminate],
        &|_signal| {
            RUNNING.store(false, Ordering::Relaxed);
        },
    )
    .map_err(|e| Error::caused_by(ErrorKind::Internal, "register shutdown signals", e))?;

    let node = create_node()?;
    let log_ipc = firefly_observability::init_ipc(&node, "camera");
    let down = config.down.as_ref().map(start_down).transpose()?;
    let stereo = StereoImagePublisher::open(&node, CAMERA_STEREO_TOPIC, Some(2))?;
    let rig = Publisher::retained(&node, CAMERA_RIG_TOPIC)?;
    rig.publish(CameraRig::nominal(down.is_some()))?;
    log::info!("CameraRig published using nominal RootSLAM geometry");
    match &config.inputs {
        StereoInputs::Packed { stereo: source } => {
            let mut slots = CaptureSlots::<STEREO_RATE_HZ>::default();
            capture_frames(
                source,
                STEREO_WIDTH,
                IMAGE_HEIGHT,
                |stamp, bytes, stride| {
                    if slots.admit(stamp) {
                        stereo.publish_yuyv(stamp, bytes, stride)?;
                        firefly_observability::pump_log_ipc(&log_ipc);
                    }
                    Ok(())
                },
            )?;
        }
        StereoInputs::Separate { left, right } => capture_separate(left, right, &stereo, &log_ipc)?,
    }
    if let Some(down) = down {
        let result = down.finish();
        firefly_observability::pump_log_ipc(&log_ipc);
        result?;
    }
    log::info!("收到终止信号，相机源退出");
    firefly_observability::pump_log_ipc(&log_ipc);
    Ok(())
}

fn capture_separate(
    left_source: &Source,
    right_source: &Source,
    stereo: &StereoImagePublisher,
    log_ipc: &firefly_observability::LogIpc,
) -> Result<()> {
    let (width, height) = (IMAGE_WIDTH, IMAGE_HEIGHT);
    log::info!(
        "相机源：左目 {} / 右目 {}（{width}×{height}）",
        left_source.device,
        right_source.device
    );

    let left_dev = Device::with_path(&left_source.device).map_err(|e| {
        Error::from(e)
            .with_operation("open camera")
            .with_context("device", &left_source.device)
    })?;
    let left_stride = configure(&left_dev, left_source.format, width, height)?;
    let mut left_stream =
        MmapStream::with_buffers(&left_dev, Type::VideoCapture, left_source.buffers)?;

    let right_dev = Device::with_path(&right_source.device).map_err(|e| {
        Error::from(e)
            .with_operation("open camera")
            .with_context("device", &right_source.device)
    })?;
    let right_stride = configure(&right_dev, right_source.format, width, height)?;
    let mut right_stream =
        MmapStream::with_buffers(&right_dev, Type::VideoCapture, right_source.buffers)?;

    left_stream.set_timeout(std::time::Duration::from_millis(100));
    right_stream.set_timeout(std::time::Duration::from_millis(100));
    let mut left_gray = Vec::new();
    let mut right_gray = Vec::new();

    while RUNNING.load(Ordering::Relaxed) {
        let stamp = monotonic_seconds()?;
        let left = read_gray(&mut left_stream, left_source, left_stride, &mut left_gray)?;
        let right = read_gray(
            &mut right_stream,
            right_source,
            right_stride,
            &mut right_gray,
        )?;
        if let (Some(left), Some(right)) = (left, right) {
            stereo.publish_planes(stamp, left, right)?;
        }
        firefly_observability::pump_log_ipc(log_ipc);
    }
    Ok(())
}

/// 按目标格式协商设备像素格式；驱动必须原样接受，否则说明内核不支持该组合。
fn configure(device: &Device, format: FrameFormat, width: usize, height: usize) -> Result<usize> {
    let requested = Format::new(width as u32, height as u32, fourcc(format));
    let actual = device.set_format(&requested)?;
    if actual.width != requested.width
        || actual.height != requested.height
        || actual.fourcc != requested.fourcc
    {
        return Err(Error::new(
            ErrorKind::Unsupported,
            format!(
                "设备不接受 {width}×{height} {}：驱动改为 {}×{} {}",
                requested.fourcc, actual.width, actual.height, actual.fourcc
            ),
        ));
    }
    Ok((actual.stride as usize).max(width * format.bytes_per_pixel()))
}

fn fourcc(format: FrameFormat) -> FourCC {
    match format {
        FrameFormat::Grey => FourCC::new(b"GREY"),
        FrameFormat::Yuyv => FourCC::new(b"YUYV"),
        FrameFormat::Z16 => FourCC::new(b"Z16 "),
    }
}

/// 返回本次采集的灰度平面。YUYV 的亮度写入可复用的缓冲。
fn read_gray<'a>(
    stream: &'a mut MmapStream<'_>,
    source: &Source,
    row_stride: usize,
    gray: &'a mut Vec<u8>,
) -> Result<Option<&'a [u8; IMAGE_SIZE]>> {
    let (bytes, meta) = match stream.next() {
        Ok(frame) => frame,
        Err(error)
            if matches!(
                error.kind(),
                std::io::ErrorKind::TimedOut | std::io::ErrorKind::WouldBlock
            ) =>
        {
            return Ok(None);
        }
        Err(error) => return Err(error.into()),
    };
    let pixel_stride = source.format.bytes_per_pixel();
    let row_bytes = IMAGE_WIDTH * pixel_stride;
    let expected = (IMAGE_HEIGHT - 1) * row_stride + row_bytes;
    let available = bytes.len().min(meta.bytesused as usize);
    if available < expected {
        log::warn!(
            "{} 帧长 {available} < 期望 {expected}（{IMAGE_WIDTH}×{IMAGE_HEIGHT} {:?}），丢帧",
            source.device,
            source.format
        );
        return Ok(None);
    }
    if row_stride == IMAGE_WIDTH && pixel_stride == 1 {
        return Ok(bytes.first_chunk());
    }
    gray.clear();
    for row in bytes[..expected].chunks(row_stride) {
        gray.extend(row[..row_bytes].iter().step_by(pixel_stride).copied());
    }
    Ok(gray.first_chunk())
}

/// `CLOCK_MONOTONIC` 秒：板载各进程共用的时间基准。
fn monotonic_seconds() -> Result<f64> {
    let time = Time::now_with_clock(ClockType::Monotonic)
        .map_err(|error| Error::caused_by(ErrorKind::Internal, "read monotonic clock", error))?;
    Ok(time.as_duration().as_secs_f64())
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn shipped_config_parses() {
        let raw = include_str!("../../../../configs/camera.toml");
        let config: Config = toml::from_str(raw).expect("configs/camera.toml");
        validate(&config).expect("valid camera config");
        assert!(matches!(config.inputs, StereoInputs::Packed { .. }));
    }

    #[test]
    fn separate_sources_remain_supported_and_mixed_inputs_are_rejected() {
        let separate = "[left]\ndevice='left'\n[right]\ndevice='right'\n";
        let config: Config = toml::from_str(separate).unwrap();
        validate(&config).unwrap();
        let packed = include_str!("../../../../configs/camera.toml");
        assert!(toml::from_str::<Config>(&format!("{separate}{packed}")).is_err());
        assert!(toml::from_str::<Config>(&format!("unknown=1\n{packed}")).is_err());
    }

    #[test]
    fn resolution_must_match_message_layout() {
        let raw = include_str!("../../../../configs/camera.toml");
        let mut config: Config = toml::from_str(raw).expect("configs/camera.toml");
        config.width = 640;
        assert!(validate(&config).is_err());
    }
}
