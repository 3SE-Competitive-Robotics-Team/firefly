use firefly_error::{Error, ErrorKind, Result};
use std::collections::VecDeque;
use std::io::{Read, Write};
use std::sync::Arc;
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::mpsc::{Receiver, RecvTimeoutError, SyncSender, TrySendError, sync_channel};
use std::time::{Duration, Instant, SystemTime, UNIX_EPOCH};

use firefly_hil::frame::{Frame, FrameReader, FrameWriter};
use firefly_hil::ingress::stereo_checksums;
use firefly_hil::protocol::{
    Hello, IMAGE_CHUNK_DATA_MAX, ImageChunkHeader, Kind, Message, ROLE_HOST, STEREO_CHUNK_SENSOR,
    VERSION,
};
use firefly_hil::topics::{SensorSubscribers as Downlink, TelemetryPublishers as Uplink};
use firefly_pubsub::camera::{DownImageMessage, FrameCadence, StereoImageMessage};
use firefly_pubsub::imu::ImuMessage;
use firefly_pubsub::node::{IpcNode, create_node};
use firefly_pubsub::viz::ScalarMessage;

use crate::config::Config;
use crate::host::{FrameSink, HostLink};

/// 优先下行队列深度，IMU、飞控姿态与指令等待可用槽位。
const DOWNLINK_QUEUE: usize = 64;
const UPLINK_QUEUE: usize = 1024;
/// IPC 轮询间隔。
const POLL: Duration = Duration::from_millis(1);
const STATS_PERIOD: Duration = Duration::from_secs(1);

#[cfg(target_os = "macos")]
fn schedule_io_thread(role: &str) {
    if let Err(error) = audio_thread_priority::promote_current_thread_to_real_time(1, 1000) {
        log::warn!("HIL {role} real-time scheduling unavailable: {error}");
    }
}

#[cfg(not(target_os = "macos"))]
fn schedule_io_thread(_: &str) {}

enum ImageBatch {
    Stereo(Box<StereoImageMessage>),
    Down(Box<DownImageMessage>),
}

/// A worker finishing or unwinding ends the shared bridge session.
struct StopOnDrop<'a>(&'a AtomicBool);

impl Drop for StopOnDrop<'_> {
    fn drop(&mut self) {
        self.0.store(true, Ordering::Relaxed);
    }
}

/// 运行双向桥，直到收到退出信号或 USB 断开。
///
/// # Errors
/// 设备缺席、端点不可用、IPC 端口创建失败或链路读写出错。
pub fn run(config: &Config) -> Result<()> {
    schedule_io_thread("IPC");
    let link = HostLink::open(config)?;
    let (writer, reader, device, interface) =
        link.split(config.link.write_buffer, config.link.read_buffer)?;
    // 设备与接口句柄必须活到两个端点线程结束，否则 macOS 可能在端点仍在使用时释放设备。
    let _keep = (device, interface);
    let node = create_node()?;
    let (down, up) = open_ports(&node)?;
    let session = session_id();
    let stop = Arc::new(AtomicBool::new(false));
    for signal in [signal_hook::consts::SIGINT, signal_hook::consts::SIGTERM] {
        signal_hook::flag::register(signal, Arc::clone(&stop))
            .map_err(|error| Error::from(error).with_operation("register signal"))?;
    }
    let (priority_tx, priority_rx) = sync_channel(DOWNLINK_QUEUE);
    // Reserve two eye images for each queued stereo pair or down-looking sample.
    let (image_tx, image_rx) = sync_channel(config.link.image_queue / 2);
    let (up_tx, up_rx) = sync_channel(UPLINK_QUEUE);
    let mut reader = FrameReader::new(reader);
    // FunctionFS enumerates before the board services start. The motor sends telemetry while idle.
    let first = wait_for_board(&mut reader, &stop, Duration::from_secs(20))?;
    let next_seq = first.header.seq.wrapping_add(1);
    up_tx
        .send((Instant::now(), first.message))
        .map_err(|_| Error::new(ErrorKind::Unavailable, "HIL uplink closed"))?;
    let writer_stop = Arc::clone(&stop);
    let writer = std::thread::Builder::new()
        .name("hil-usb-out".into())
        .spawn(move || usb_writer(writer, priority_rx, image_rx, session, writer_stop))?;
    let reader_stop = Arc::clone(&stop);
    let reader = std::thread::Builder::new()
        .name("hil-usb-in".into())
        .spawn(move || usb_reader(reader, next_seq, up_tx, reader_stop))?;
    log::info!("HIL 链路已打开，session={session:#x}");
    let result = ipc_loop(
        down,
        up,
        &priority_tx,
        &image_tx,
        &up_rx,
        &stop,
        &config.link,
    );
    stop.store(true, Ordering::Relaxed);
    drop(priority_tx);
    drop(image_tx);
    drop(up_rx);
    let writer = writer
        .join()
        .map_err(|_| Error::new(ErrorKind::Internal, "USB 写线程 panic"));
    let reader = reader
        .join()
        .map_err(|_| Error::new(ErrorKind::Internal, "USB 读线程 panic"));
    writer??;
    reader??;
    result?;
    log::info!("HIL 链路已退出");
    Ok(())
}

fn open_ports(node: &IpcNode) -> Result<(Downlink, Uplink)> {
    Ok((
        Downlink::open(node, "Firefly")?,
        Uplink::open(node, "Firefly")?,
    ))
}

#[allow(clippy::needless_pass_by_value)]
fn usb_writer(
    mut sink: impl FrameSink,
    priority: Receiver<Message>,
    images: Receiver<ImageBatch>,
    session: u64,
    stop: Arc<AtomicBool>,
) -> Result<()> {
    let _stop_on_exit = StopOnDrop(&stop);
    schedule_io_thread("USB OUT");
    let mut writer = FrameWriter::new(&mut sink);
    writer.set_session(session);
    writer
        .write_message(&Message::Hello(Hello {
            version: VERSION,
            role: ROLE_HOST,
            session,
        }))
        .map_err(|error| Error::from(error).with_operation("写 hello"))?;
    let mut next_image_id = 0_u32;
    let mut idle_since = Some(Instant::now());
    while !stop.load(Ordering::Relaxed) {
        let mut wrote = false;
        // 每个图像块提交前检查 IMU 和指令。
        while !stop.load(Ordering::Relaxed)
            && let Ok(message) = priority.try_recv()
        {
            writer.write_message(&message).map_err(|error| {
                Error::from(error)
                    .with_operation("write HIL message")
                    .with_context("kind", message.kind().name())
            })?;
            wrote = true;
        }
        if let Ok(message) = images.try_recv() {
            write_image(&mut writer, &message, &priority, &mut next_image_id, &stop)?;
            idle_since = Some(Instant::now());
            continue;
        }
        if wrote {
            idle_since = Some(Instant::now());
            continue;
        }
        match priority.recv_timeout(Duration::from_millis(1)) {
            Ok(message) => {
                writer.write_message(&message).map_err(|error| {
                    Error::from(error)
                        .with_operation("write HIL message")
                        .with_context("kind", message.kind().name())
                })?;
                idle_since = Some(Instant::now());
            }
            Err(RecvTimeoutError::Timeout) => {
                if idle_since.is_some_and(|t| t.elapsed() >= Duration::from_millis(100)) {
                    writer
                        .get_mut()
                        .drain()
                        .map_err(|e| Error::from(e).with_operation("drain idle HIL OUT"))?;
                    idle_since = None;
                }
            }
            Err(RecvTimeoutError::Disconnected) => break,
        }
    }
    writer
        .into_inner()
        .drain()
        .map_err(|e| Error::from(e).with_operation("drain HIL OUT"))
}

/// 把一张完整图像按块写出；每块之间排空高优先队列。
fn write_image(
    writer: &mut FrameWriter<impl Write>,
    message: &ImageBatch,
    priority: &Receiver<Message>,
    next_image_id: &mut u32,
    stop: &AtomicBool,
) -> Result<()> {
    match message {
        ImageBatch::Stereo(image) => write_chunks(
            writer,
            priority,
            image.timestamp,
            STEREO_CHUNK_SENSOR,
            &image.data,
            next_image_id,
            stop,
        ),
        ImageBatch::Down(image) => write_chunks(
            writer,
            priority,
            image.timestamp,
            3,
            &image.data,
            next_image_id,
            stop,
        ),
    }
}

fn write_chunks(
    writer: &mut FrameWriter<impl Write>,
    priority: &Receiver<Message>,
    timestamp: f64,
    sensor_id: u8,
    data: &[u8],
    next_image_id: &mut u32,
    stop: &AtomicBool,
) -> Result<()> {
    let count = u16::try_from(data.len().div_ceil(IMAGE_CHUNK_DATA_MAX).max(1))
        .map_err(|_| Error::new(ErrorKind::OutOfRange, "图像块数过多"))?;
    let image_id = *next_image_id;
    *next_image_id = next_image_id.wrapping_add(1);
    for (index, chunk) in data.chunks(IMAGE_CHUNK_DATA_MAX).enumerate() {
        if stop.load(Ordering::Relaxed) {
            break;
        }
        let header = ImageChunkHeader {
            timestamp,
            sensor_id,
            image_id,
            chunk_index: u16::try_from(index).unwrap_or(0),
            chunk_count: count,
        };
        let encoded = header.encode();
        writer
            .write_parts(Kind::ImageChunk, timestamp, &[&encoded, chunk])
            .map_err(|error| Error::from(error).with_operation("写图像块"))?;
        // 一块最多挡住 IMU 约 0.4ms；这里把积压的 IMU/指令立刻插出去。
        while !stop.load(Ordering::Relaxed)
            && let Ok(message) = priority.try_recv()
        {
            writer.write_message(&message).map_err(|error| {
                Error::from(error)
                    .with_operation("write HIL message")
                    .with_context("kind", message.kind().name())
            })?;
        }
    }
    Ok(())
}

fn wait_for_board(
    reader: &mut FrameReader<impl Read>,
    stop: &AtomicBool,
    timeout: Duration,
) -> Result<Frame> {
    let deadline = Instant::now() + timeout;
    while !stop.load(Ordering::Relaxed) {
        match reader.read_frame() {
            Ok(frame) => return Ok(frame),
            Err(error) if firefly_hil::frame::is_retryable(&error) => {
                if Instant::now() >= deadline {
                    return Err(Error::new(
                        ErrorKind::Timeout,
                        "waiting for first HIL board telemetry",
                    ));
                }
            }
            Err(error) => {
                return Err(Error::from(error).with_operation("read first HIL board telemetry"));
            }
        }
    }
    Err(Error::new(
        ErrorKind::Interrupted,
        "HIL startup interrupted",
    ))
}

#[allow(clippy::needless_pass_by_value)]
fn usb_reader(
    mut reader: FrameReader<impl Read>,
    mut next_seq: u64,
    queue: SyncSender<(Instant, Message)>,
    stop: Arc<AtomicBool>,
) -> Result<()> {
    let _stop_on_exit = StopOnDrop(&stop);
    schedule_io_thread("USB IN");
    while !stop.load(Ordering::Relaxed) {
        match reader.read_frame() {
            Ok(frame) => {
                if frame.header.seq != next_seq {
                    return Err(Error::new(
                        ErrorKind::InvalidData,
                        format!(
                            "HIL uplink sequence gap: expected {next_seq}, received {}",
                            frame.header.seq
                        ),
                    ));
                }
                next_seq = next_seq.wrapping_add(1);
                if queue.send((Instant::now(), frame.message)).is_err() {
                    break;
                }
            }
            Err(error) if firefly_hil::frame::is_retryable(&error) => {}
            Err(error) => return Err(Error::from(error).with_operation("read actuator endpoint")),
        }
    }
    Ok(())
}

#[allow(clippy::too_many_lines)] // 单一 IPC 轮询循环，分支与消息类型一一对应
#[allow(clippy::needless_pass_by_value)] // 端口所有权随本轮循环结束释放
fn ipc_loop(
    down: Downlink,
    up: Uplink,
    priority_tx: &SyncSender<Message>,
    image_tx: &SyncSender<ImageBatch>,
    up_rx: &Receiver<(Instant, Message)>,
    stop: &AtomicBool,
    options: &crate::config::Link,
) -> Result<()> {
    let mut stereo_cadence = FrameCadence::default();
    let mut down_cadence = FrameCadence::default();
    let mut last_imu_stamp = f64::NAN;
    let mut last_image_stamp = f64::NAN;
    let mut last_timestamp_log = Instant::now();
    let mut stats = StatsCounters::default();
    let mut last_stats = Instant::now();
    let mut last_heartbeat = Instant::now();
    let mut session = 0_u64;
    let mut imu_batch: Vec<ImuMessage> = Vec::with_capacity(options.imu_batch);
    let (responses, rx) = sync_channel(4);
    crate::mission::serve(priority_tx.clone(), rx)?;
    let mut priority = Priority {
        tx: priority_tx,
        pending: None,
    };
    let mut previous_end = Instant::now();
    let mut last_slow_report = None;
    while !stop.load(Ordering::Relaxed) {
        let mut activity = false;
        // 上行积压时每个轮询周期也给下行 IMU 和飞控姿态一次发送机会。
        let uplink_start = Instant::now();
        while let Ok((received, message)) = up_rx.try_recv() {
            if let Message::MissionReply(id, body) = message {
                let _ = responses.try_send((id, body));
            } else {
                dispatch_uplink(
                    &up,
                    &mut stats,
                    &mut session,
                    message,
                    last_imu_stamp,
                    received,
                )?;
            }
            activity = true;
            if uplink_start.elapsed() >= POLL {
                break;
            }
        }
        let sensors_start = Instant::now();
        activity |= priority.sensors(
            &down,
            &mut imu_batch,
            options.imu_batch,
            &mut last_imu_stamp,
        )?;
        // 图像按周期节流：板端 VIO 处理不过来的帧在主机侧丢弃，不排队进 USB。
        let images_start = Instant::now();
        let mut pending_stereo = None;
        let mut pending_down = None;
        while let Ok(Some(sample)) = down.stereo.receive() {
            pending_stereo = Some(sample);
            activity = true;
        }
        while let Ok(Some(sample)) = down.down.receive() {
            pending_down = Some(sample);
            activity = true;
        }
        if let Some(image) =
            pending_down.filter(|im| down_cadence.admit(im.timestamp, options.down_rate_hz))
        {
            let stamp = image.timestamp;
            let sum = image.data.iter().map(|&pixel| u64::from(pixel)).sum();
            if try_image(image_tx, ImageBatch::Down(Box::new(*image)), &mut stats)? {
                record_checksum(&mut stats, 3, stamp, sum);
            }
        }
        if let Some(image) = pending_stereo
            .filter(|im| stereo_cadence.admit_period(im.timestamp, options.image_period_s))
        {
            last_image_stamp = image.timestamp;
            enqueue_stereo(image_tx, Box::new(*image), &mut stats)?;
        }
        if priority.pending.is_none() && last_heartbeat.elapsed() >= Duration::from_millis(500) {
            // 主机在线但暂无 IMU 时也要让板端心跳新鲜，避免看门狗误恢复 adb。
            priority.offer(Message::Ping(stats.heartbeat))?;
            stats.heartbeat = stats.heartbeat.wrapping_add(1);
            last_heartbeat = Instant::now();
        }
        if last_timestamp_log.elapsed() >= STATS_PERIOD {
            log::debug!("hil 时间戳：imu={last_imu_stamp:.3}s image={last_image_stamp:.3}s");
            last_timestamp_log = Instant::now();
        }
        if last_stats.elapsed() >= STATS_PERIOD {
            let gap = stats.max_control_gap;
            if gap > 0.05 {
                log::warn!("控制时间戳间隙 {gap:.3}s");
            }
            let age_mean_ms = if stats.control_age_count == 0 {
                0.0
            } else {
                stats.control_age_sum / stats.control_age_count as f64 * 1000.0
            };
            log::info!(
                "hil 计数：control={} odom={} telemetry={} 图像丢帧={} 校验ok={} 校验不一致={} 校验未匹配={} 控制老化 均值={age_mean_ms:.1}ms 最大={:.1}ms",
                stats.control,
                stats.odometry,
                stats.telemetry,
                stats.dropped_images,
                stats.image_checks_ok,
                stats.image_mismatch,
                stats.image_unmatched,
                stats.control_age_max * 1000.0
            );
            publish_stats(&up, &mut stats, last_imu_stamp.max(0.0));
            last_stats = Instant::now();
        }
        let end = Instant::now();
        if end - previous_end >= Duration::from_millis(20)
            && last_slow_report.is_none_or(|last| end - last >= STATS_PERIOD)
        {
            let [idle, uplink, sensors, images] = [
                uplink_start - previous_end,
                sensors_start - uplink_start,
                images_start - sensors_start,
                end - images_start,
            ]
            .map(|t| t.as_micros());
            log::warn!(
                "HIL IPC loop imu_s={last_imu_stamp:.3} idle_us={idle} uplink_us={uplink} downlink_sensors_us={sensors} images_and_stats_us={images}"
            );
            last_slow_report = Some(end);
        }
        previous_end = end;
        if !activity {
            std::thread::sleep(POLL);
        }
    }
    Ok(())
}

struct Priority<'a> {
    tx: &'a SyncSender<Message>,
    pending: Option<Message>,
}

impl Priority<'_> {
    fn offer(&mut self, message: Message) -> std::io::Result<bool> {
        debug_assert!(self.pending.is_none());
        match self.tx.try_send(message) {
            Ok(()) => Ok(true),
            Err(TrySendError::Full(message)) => {
                self.pending = Some(message);
                Ok(false)
            }
            Err(TrySendError::Disconnected(_)) => Err(std::io::Error::new(
                std::io::ErrorKind::BrokenPipe,
                "USB 写线程已退出",
            )),
        }
    }

    fn sensors(
        &mut self,
        down: &Downlink,
        batch: &mut Vec<ImuMessage>,
        limit: usize,
        stamp: &mut f64,
    ) -> Result<bool> {
        let mut sent = false;
        if let Some(message) = self.pending.take() {
            if !self.offer(message)? {
                return Ok(false);
            }
            sent = true;
        }
        sent |= down
            .requests
            .drain_while(None, |message| self.offer(message))?;
        if self.pending.is_some() {
            return Ok(true);
        }
        while batch.len() < limit
            && let Some(sample) = down.imu.receive()?
        {
            batch.push(*sample.payload());
        }
        if let Some(last) = batch.last() {
            *stamp = last.timestamp;
            if !self.offer(Message::Imu(std::mem::take(batch)))? {
                return Ok(true);
            }
            sent = true;
        }
        while let Some(sample) = down.fc_attitude.receive()? {
            sent = true;
            if !self.offer(Message::FcAttitude(*sample))? {
                break;
            }
        }
        Ok(sent)
    }
}

fn record_checksum(stats: &mut StatsCounters, side: u8, stamp: f64, sum: u64) {
    if stats.sent_images.len() >= 64 {
        stats.sent_images.pop_front();
    }
    stats.sent_images.push_back((side, stamp.to_bits(), sum));
}

/// 板端回传的像素和必须与主机下发的完全一致；不一致说明 USB 传输损坏。
fn check_image_checksum(stats: &mut StatsCounters, scalar: &ScalarMessage) {
    let len = (scalar.entity_len as usize).min(scalar.entity.len());
    let Ok(entity) = std::str::from_utf8(&scalar.entity[..len]) else {
        return;
    };
    let Some(side) = entity
        .strip_prefix("hil/camera/")
        .and_then(|side| match side {
            "left" => Some(0_u8),
            "right" => Some(1_u8),
            "down" => Some(3_u8),
            _ => None,
        })
    else {
        return;
    };
    if scalar.scalar_count < 4 {
        return;
    }
    let bits = scalar.scalars[0].to_bits();
    let sum = scalar.scalars[1] as u64;
    let Some(index) = stats
        .sent_images
        .iter()
        .position(|&(entry_side, entry_bits, _)| entry_side == side && entry_bits == bits)
    else {
        stats.image_unmatched += 1;
        return;
    };
    let (_, _, expected) = stats.sent_images.remove(index).expect("索引来自 iter");
    if expected == sum {
        stats.image_checks_ok += 1;
    } else {
        stats.image_mismatch += 1;
        log::warn!(
            "图像校验不一致 side={side} ts={:.3} 期望和={expected} 板端和={sum}",
            scalar.scalars[0]
        );
    }
}

fn enqueue_stereo(
    tx: &SyncSender<ImageBatch>,
    image: Box<StereoImageMessage>,
    stats: &mut StatsCounters,
) -> Result<()> {
    let stamp = image.timestamp;
    let checksums = stereo_checksums(&image.data);
    if try_image(tx, ImageBatch::Stereo(image), stats)? {
        for (side, sum) in [0, 1].into_iter().zip(checksums) {
            record_checksum(stats, side, stamp, sum);
        }
    }
    Ok(())
}

fn try_image(
    tx: &SyncSender<ImageBatch>,
    message: ImageBatch,
    stats: &mut StatsCounters,
) -> Result<bool> {
    let image_count = match message {
        ImageBatch::Stereo(..) => 2,
        ImageBatch::Down(_) => 1,
    };
    match tx.try_send(message) {
        Ok(()) => Ok(true),
        Err(TrySendError::Disconnected(_)) => {
            Err(Error::new(ErrorKind::Unavailable, "USB 写线程已退出"))
        }
        Err(TrySendError::Full(_)) => {
            stats.dropped_images += image_count;
            Ok(false)
        }
    }
}

#[derive(Default)]
struct StatsCounters {
    control: u64,
    odometry: u64,
    telemetry: u64,
    dropped_images: u64,
    board_dropped_images: u64,
    max_control_gap: f64,
    last_control_dispatch: Option<Instant>,
    max_dispatch_gap: Duration,
    last_control_read: Option<Instant>,
    max_control_read_gap: Duration,
    max_control_queue_wait: Duration,
    last_control_time: f64,
    /// 控制所用 IMU 时刻相对主机最新下行 IMU 的滞后（秒）。
    control_age_sum: f64,
    control_age_max: f64,
    control_age_count: u64,
    heartbeat: u64,
    /// 已下发图像的 `(side, 时间戳位, 像素和)`，用于和板端回传校验和比对。
    sent_images: VecDeque<(u8, u64, u64)>,
    image_checks_ok: u64,
    image_mismatch: u64,
    image_unmatched: u64,
}

fn dispatch_uplink(
    ports: &Uplink,
    stats: &mut StatsCounters,
    session: &mut u64,
    message: Message,
    latest_imu_stamp: f64,
    received: Instant,
) -> Result<()> {
    if *session == 0 {
        *session = 1;
    }
    match &message {
        Message::Sticks(control) => {
            let now = Instant::now();
            stats.max_control_queue_wait = stats.max_control_queue_wait.max(now - received);
            if let Some(last) = stats.last_control_read.replace(received) {
                stats.max_control_read_gap = stats.max_control_read_gap.max(received - last);
            }
            if let Some(last) = stats.last_control_dispatch.replace(now) {
                stats.max_dispatch_gap = stats.max_dispatch_gap.max(now - last);
            }
            if stats.last_control_time > 0. {
                stats.max_control_gap = stats
                    .max_control_gap
                    .max(control.state_time - stats.last_control_time);
            }
            if latest_imu_stamp.is_finite() {
                let age = latest_imu_stamp - control.state_time;
                if age.is_finite() && age > -0.005 {
                    stats.control_age_sum += age.max(0.);
                    stats.control_age_max = stats.control_age_max.max(age);
                    stats.control_age_count += 1;
                }
            }
            stats.last_control_time = control.state_time;
            stats.control += 1;
        }
        Message::Odometry(_) | Message::CorrectedOdometry(_) => stats.odometry += 1,
        Message::Scalar(scalar) => {
            check_image_checksum(stats, scalar);
            stats.telemetry += 1;
        }
        Message::Log(_) => {}
        Message::Stats(board) => {
            stats.board_dropped_images = board.dropped_images;
            return Ok(());
        }
        Message::HelloAck(ack) => {
            log::info!("board handshake: {ack:?}");
            return Ok(());
        }
        Message::Pong(_) => return Ok(()),
        _ => stats.telemetry += 1,
    }
    ports.publish(message).map_err(Error::from)
}

fn publish_stats(ports: &Uplink, stats: &mut StatsCounters, timestamp: f64) {
    let mut link = ScalarMessage::base(timestamp, "hil/link");
    link.scalars = [
        stats.control as f64,
        stats.odometry as f64,
        stats.telemetry as f64,
        stats.dropped_images as f64,
    ];
    link.scalar_count = 4;
    if let Err(error) = ports.publish(Message::Scalar(link)) {
        log::warn!("发布 hil/link 失败：{error}");
    }
    if stats.control > 0 {
        let mut timing = ScalarMessage::base(timestamp, "hil/control_timing");
        timing.scalars = [
            stats.max_control_gap,
            stats.max_dispatch_gap.as_secs_f64(),
            stats.control_age_max,
            stats.max_control_queue_wait.as_secs_f64(),
        ];
        timing.scalar_count = 4;
        if stats.max_dispatch_gap >= Duration::from_millis(50) {
            log::warn!(
                "HIL control dispatch capture_s={timestamp:.3} sample_gap_us={:.0} read_gap_us={} queue_wait_us={} dispatch_gap_us={}",
                stats.max_control_gap * 1e6,
                stats.max_control_read_gap.as_micros(),
                stats.max_control_queue_wait.as_micros(),
                stats.max_dispatch_gap.as_micros()
            );
        }
        if let Err(error) = ports.publish(Message::Scalar(timing)) {
            log::warn!("发布 hil/control_timing 失败：{error}");
        }
    }
    stats.max_control_gap = 0.0;
    stats.max_dispatch_gap = Duration::ZERO;
    stats.max_control_read_gap = Duration::ZERO;
    stats.max_control_queue_wait = Duration::ZERO;
    stats.control = 0;
    stats.odometry = 0;
    stats.telemetry = 0;
    stats.dropped_images = 0;
    stats.image_checks_ok = 0;
    stats.image_mismatch = 0;
    stats.image_unmatched = 0;
    stats.control_age_sum = 0.0;
    stats.control_age_max = 0.0;
    stats.control_age_count = 0;
}

fn session_id() -> u64 {
    let nanos = SystemTime::now()
        .duration_since(UNIX_EPOCH)
        .map_or(0, |elapsed| elapsed.as_nanos());
    (nanos as u64) ^ (u64::from(std::process::id()) << 32)
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::io::ErrorKind;

    #[test]
    fn saturated_downlink_leaves_following_samples_in_ipc_and_resumes_in_order() {
        let node = create_node().unwrap();
        let prefix = format!("Test/HilPriority/{}", std::process::id());
        let down = Downlink::open(&node, &prefix).unwrap();
        let inputs = firefly_hil::topics::RequestsPublishers::open(&node, &prefix).unwrap();
        let (tx, rx) = sync_channel(1);
        tx.send(Message::Ping(9)).unwrap();
        let mut priority = Priority {
            tx: &tx,
            pending: None,
        };
        let mut batch = Vec::new();
        let mut stamp = 0.;
        let frames = [1., 2.].map(|timestamp| {
            Message::Airframe(firefly_pubsub::plant::AirframeMessage {
                timestamp,
                ..Default::default()
            })
        });
        for frame in &frames {
            inputs.publish(frame.clone()).unwrap();
        }
        assert!(priority.sensors(&down, &mut batch, 8, &mut stamp).unwrap());
        assert!(!priority.sensors(&down, &mut batch, 8, &mut stamp).unwrap());
        assert_eq!(rx.try_recv().unwrap(), Message::Ping(9));
        for expected in frames {
            assert!(priority.sensors(&down, &mut batch, 8, &mut stamp).unwrap());
            assert_eq!(rx.try_recv().unwrap(), expected);
        }
        assert!(!priority.sensors(&down, &mut batch, 8, &mut stamp).unwrap());
        assert!(rx.try_recv().is_err());
    }

    #[test]
    fn startup_returns_first_board_message_and_keeps_the_next_frame() {
        let mut bytes = Vec::new();
        let mut writer = FrameWriter::new(&mut bytes);
        writer.write_message(&Message::Ping(17)).unwrap();
        writer.write_message(&Message::Ping(18)).unwrap();
        let mut reader = FrameReader::new(bytes.as_slice());
        let first =
            wait_for_board(&mut reader, &AtomicBool::new(false), Duration::from_secs(1)).unwrap();
        assert_eq!(first.message, Message::Ping(17));
        assert_eq!(reader.read_frame().unwrap().message, Message::Ping(18));
    }

    #[test]
    fn restarted_board_uplink_ends_the_capture_before_forwarding_new_data() {
        let mut restarted = FrameWriter::new(Vec::new());
        restarted.write_message(&Message::Ping(18)).unwrap();
        let bytes = restarted.into_inner();
        let (tx, rx) = sync_channel(1);
        let stop = Arc::new(AtomicBool::new(false));
        let error = usb_reader(
            FrameReader::new(bytes.as_slice()),
            92,
            tx,
            Arc::clone(&stop),
        )
        .unwrap_err();
        assert!(error.to_string().contains("expected 92, received 0"));
        assert!(stop.load(Ordering::Relaxed));
        assert!(rx.try_recv().is_err());
    }

    #[test]
    fn uplink_read_failure_stops_the_other_workers() {
        let (tx, rx) = sync_channel(1);
        let stop = Arc::new(AtomicBool::new(false));
        let result = usb_reader(
            FrameReader::new(std::io::Cursor::new(vec![
                0;
                firefly_hil::protocol::HEADER_LEN
            ])),
            0,
            tx,
            Arc::clone(&stop),
        );
        assert!(result.is_err());
        assert!(stop.load(Ordering::Relaxed));
        assert!(rx.try_recv().is_err());
    }

    #[test]
    fn writer_failure_stops_the_other_workers() {
        struct FailingWriter;
        impl FrameSink for FailingWriter {
            fn drain(&mut self) -> std::io::Result<()> {
                self.flush()
            }
        }
        impl Write for FailingWriter {
            fn write(&mut self, _: &[u8]) -> std::io::Result<usize> {
                Err(std::io::Error::new(
                    ErrorKind::BrokenPipe,
                    "injected endpoint failure",
                ))
            }
            fn flush(&mut self) -> std::io::Result<()> {
                Ok(())
            }
        }
        let (_priority, priority_rx) = sync_channel(1);
        let (_images, image_rx) = sync_channel(1);
        let stop = Arc::new(AtomicBool::new(false));
        assert!(usb_writer(FailingWriter, priority_rx, image_rx, 1, Arc::clone(&stop)).is_err());
        assert!(stop.load(Ordering::Relaxed));
    }

    #[test]
    fn worker_panic_stops_the_other_workers() {
        struct PanickingReader;
        impl Read for PanickingReader {
            fn read(&mut self, _: &mut [u8]) -> std::io::Result<usize> {
                panic!("injected endpoint panic")
            }
        }
        let (tx, _rx) = sync_channel(1);
        let stop = Arc::new(AtomicBool::new(false));
        let task_stop = Arc::clone(&stop);
        let worker = std::thread::spawn(move || {
            usb_reader(FrameReader::new(PanickingReader), 0, tx, task_stop)
        });
        assert!(worker.join().is_err());
        assert!(stop.load(Ordering::Relaxed));
    }

    #[test]
    fn stereo_admission_never_leaves_half_a_pair() {
        let (tx, rx) = sync_channel(1);
        let mut stats = StatsCounters::default();
        let stereo = StereoImageMessage {
            timestamp: 1.,
            ..Default::default()
        };
        enqueue_stereo(&tx, Box::new(stereo), &mut stats).unwrap();
        enqueue_stereo(&tx, Box::new(stereo), &mut stats).unwrap();
        assert_eq!(stats.dropped_images, 2);
        assert_eq!(
            stats.sent_images.len(),
            2,
            "only admitted images await checksums"
        );
        let ImageBatch::Stereo(image) = rx.try_recv().unwrap() else {
            panic!("expected stereo")
        };
        assert_eq!(image.timestamp, 1.);
        assert!(rx.try_recv().is_err());
        enqueue_stereo(&tx, Box::new(stereo), &mut stats).unwrap();
        assert!(matches!(rx.try_recv(), Ok(ImageBatch::Stereo(..))));
        drop(rx);
        assert!(enqueue_stereo(&tx, image, &mut stats).is_err());
    }

    #[test]
    fn image_cadence_preserves_phase_and_skips_stalled_periods() {
        let period = 1. / 30.;
        let mut cadence = FrameCadence::default();
        for frame in 0..600 {
            let stamp = (f64::from(frame) * period * 1000.).round() / 1000.;
            assert!(cadence.admit_period(stamp, period));
            assert!(!cadence.admit_period(stamp + 0.005, period));
        }
        assert!(cadence.admit_period(24., period));
        assert!(!cadence.admit_period(24.001, period));
    }
}
