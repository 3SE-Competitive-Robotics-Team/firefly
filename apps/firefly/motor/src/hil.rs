//! USB 写端点阻塞时施加背压，不丢弃控制消息。

use std::fs::OpenOptions;
use std::io::{BufWriter, Write};
use std::os::unix::fs::PermissionsExt;
use std::sync::atomic::{AtomicBool, Ordering};
use std::time::{Duration, Instant};

use firefly_hil::frame::FrameWriter;
use firefly_hil::gadget::endpoint_file_at;
use firefly_hil::protocol::{HEADER_LEN, Kind, MAX_FRAGMENT};
use firefly_hil::protocol::{Message, Stats};
use firefly_hil::topics::TelemetrySubscribers as Ports;
use firefly_pubsub::node::create_node;
use iceoryx2_bb_posix::signal::{FetchableSignal, SignalGuard, SignalHandler};

const HIL_INSTANCE: &str = "hil";
/// 上行端点在功能内的序号（第二个数据端点）。
const UPLINK_ENDPOINT: usize = 1;
/// 无数据轮询间隔。
const POLL: Duration = Duration::from_millis(1);
const STATS_PERIOD: Duration = Duration::from_secs(1);

static RUNNING: AtomicBool = AtomicBool::new(true);

pub fn run() -> firefly_error::Result<()> {
    firefly_observability::with_background_logging(Some("motor"), run_endpoint)
}

fn run_endpoint() -> firefly_error::Result<()> {
    let _guard: SignalGuard = SignalHandler::register_multiple_signals(
        &vec![FetchableSignal::Interrupt, FetchableSignal::Terminate],
        &|_signal| RUNNING.store(false, Ordering::Relaxed),
    )
    .map_err(|e| {
        firefly_error::Error::caused_by(
            firefly_error::ErrorKind::Internal,
            "register shutdown signals",
            e,
        )
    })?;
    let node = create_node()?;
    let ports = Ports::open(&node, "Firefly")?;
    forward(&ports)
}

fn forward(ports: &Ports) -> firefly_error::Result<()> {
    let path = endpoint_file_at(HIL_INSTANCE, UPLINK_ENDPOINT)?;
    let file = OpenOptions::new().write(true).open(&path)?;
    log::info!("HIL 执行器端点 {}", path.display());

    // FrameWriter flushes each message. Submit its header and payload together to FunctionFS.
    let mut writer = FrameWriter::new(BufWriter::with_capacity(HEADER_LEN + MAX_FRAGMENT, file));
    let dir = firefly_mission::runtime_dir();
    std::fs::create_dir_all(&dir)?;
    let socket = dir.join("hil-replies.sock");
    if socket.exists() {
        std::fs::remove_file(&socket)?;
    }
    let replies = std::os::unix::net::UnixDatagram::bind(&socket)?;
    std::fs::set_permissions(socket, std::fs::Permissions::from_mode(0o600))?;
    replies.set_nonblocking(true)?;
    let mut packet = [0; 8 + firefly_hil::protocol::MISSION_BODY_MAX];
    let mut stats = Stats::default();
    let mut last_stats = Instant::now();
    while RUNNING.load(Ordering::Relaxed) {
        let mut wrote = drain_control(&mut writer, ports, &mut stats)?;
        match replies.recv(&mut packet) {
            Ok(n) if n > 8 => {
                let id = u64::from_le_bytes(
                    packet[..8]
                        .try_into()
                        .expect("packet has an eight-byte ID when n > 8"),
                );
                writer.write_message(&Message::MissionReply(id, packet[8..n].to_vec()))?;
                wrote = true;
            }
            Ok(_) => (),
            Err(e) if e.kind() == std::io::ErrorKind::WouldBlock => (),
            Err(e) => return Err(e.into()),
        }
        wrote |= ports.drain(None, |message| {
            if matches!(message, Message::Sticks(_)) {
                writer.write_message(&message)?;
                stats.control_messages += 1;
            } else {
                write_telemetry(&mut writer, ports, &message, &mut stats)?;
            }
            Ok(())
        })?;
        if last_stats.elapsed() >= STATS_PERIOD {
            wrote |= drain_control(&mut writer, ports, &mut stats)?;
            stats.uplink_backlog = 0;
            writer.write_message(&Message::Stats(stats))?;
            last_stats = Instant::now();
        }
        if !wrote {
            std::thread::sleep(POLL);
        }
    }
    log::info!("motor --hil 退出");
    Ok(())
}

fn write_telemetry<W: Write>(
    writer: &mut FrameWriter<W>,
    ports: &Ports,
    message: &Message,
    stats: &mut Stats,
) -> std::io::Result<()> {
    if matches!(
        message,
        Message::Depth(_)
            | Message::Voxels(_)
            | Message::Viz(_)
            | Message::Scalar(_)
            | Message::Log(_)
    ) {
        ports.drain(Some(Kind::VioPrediction), |prediction| {
            write_with_control_priority(writer, ports, &prediction, stats)?;
            stats.telemetry_messages += 1;
            Ok(())
        })?;
    }
    write_with_control_priority(writer, ports, message, stats)?;
    if !matches!(message, Message::Log(_)) {
        stats.telemetry_messages += 1;
    }
    Ok(())
}

fn write_with_control_priority<W: Write>(
    writer: &mut FrameWriter<W>,
    ports: &Ports,
    message: &Message,
    stats: &mut Stats,
) -> std::io::Result<()> {
    // Check between individual messages, including messages from the same queue.
    drain_control(writer, ports, stats)?;
    writer.write_message(message)
}

fn drain_control<W: Write>(
    writer: &mut FrameWriter<W>,
    ports: &Ports,
    stats: &mut Stats,
) -> std::io::Result<bool> {
    ports.drain(Some(Kind::Sticks), |message| {
        writer.write_message(&message)?;
        stats.control_messages += 1;
        Ok(())
    })
}

#[cfg(test)]
mod tests {
    use super::*;
    use firefly_hil::frame::FrameReader;
    use firefly_hil::protocol::{Kind, decode_header};
    use firefly_pubsub::sticks::{STICKS_BUFFER_SIZE, SticksMessage};
    use firefly_pubsub::{log::LogMessage, publish::Publisher, viz::ScalarMessage};

    struct ControlDuringWrite {
        bytes: Vec<u8>,
        frame_start: usize,
        control: Publisher<SticksMessage>,
        tick: u64,
    }

    impl Write for ControlDuringWrite {
        fn write(&mut self, bytes: &[u8]) -> std::io::Result<usize> {
            self.bytes.extend_from_slice(bytes);
            Ok(bytes.len())
        }

        fn flush(&mut self) -> std::io::Result<()> {
            let header = decode_header(
                self.bytes[self.frame_start..self.frame_start + HEADER_LEN]
                    .try_into()
                    .unwrap(),
            )?;
            self.frame_start = self.bytes.len();
            if header.kind != Kind::Sticks {
                self.tick += 1;
                assert_eq!(
                    self.control
                        .publish_counted(SticksMessage {
                            state_time: self.tick as f64,
                            ..Default::default()
                        })
                        .unwrap()
                        .0,
                    1
                );
            }
            Ok(())
        }
    }

    #[test]
    fn arriving_control_precedes_each_pending_scalar_and_log() {
        let node = create_node().unwrap();
        let unique = std::time::SystemTime::now()
            .duration_since(std::time::UNIX_EPOCH)
            .unwrap()
            .as_nanos();
        let prefix = format!("Test/HilControlPriority/{}/{unique}", std::process::id());
        let topic = format!("{prefix}/Sticks");
        let control = Ports::open(&node, &prefix).unwrap();
        let publisher =
            Publisher::with_topic_and_buffer(&node, &topic, Some(STICKS_BUFFER_SIZE)).unwrap();
        let predictions = Publisher::with_topic_buffer_publishers(
            &node,
            &format!("{prefix}/VioPrediction"),
            Some(firefly_pubsub::odom::VIO_PREDICTION_BUFFER_SIZE),
            Some(1),
        )
        .unwrap();
        let mut writer = FrameWriter::new(ControlDuringWrite {
            bytes: Vec::new(),
            frame_start: 0,
            control: publisher,
            tick: 0,
        });
        let mut stats = Stats::default();
        let mut expected = Vec::new();
        for sequence in 0..2 {
            let prediction = firefly_pubsub::odom::VioPrediction {
                sequence,
                ..Default::default()
            };
            assert_eq!(predictions.publish_counted(prediction).unwrap().0, 1);
            let mut scalar = ScalarMessage::base(1., "hil/board");
            scalar.scalar_count = 4;
            scalar.sequence = sequence;
            let message = Message::Scalar(scalar);
            write_telemetry(&mut writer, &control, &message, &mut stats).unwrap();
            if sequence > 0 {
                expected.push(Message::Sticks(SticksMessage {
                    state_time: (sequence * 2) as f64,
                    ..Default::default()
                }));
            }
            expected.push(Message::VioPrediction(prediction));
            expected.push(Message::Sticks(SticksMessage {
                state_time: (sequence * 2 + 1) as f64,
                ..Default::default()
            }));
            expected.push(message);
        }
        for sequence in 0..2 {
            let message = Message::Log(LogMessage {
                sequence,
                ..Default::default()
            });
            write_telemetry(&mut writer, &control, &message, &mut stats).unwrap();
            expected.push(Message::Sticks(SticksMessage {
                state_time: (sequence + 4) as f64,
                ..Default::default()
            }));
            expected.push(message);
        }
        let output = writer.into_inner();
        let mut reader = FrameReader::new(output.bytes.as_slice());
        let mut actual = Vec::new();
        while let Ok(frame) = reader.read_frame() {
            actual.push(frame.message);
        }
        assert_eq!(actual, expected);
        assert_eq!(stats.control_messages, 5);
        assert_eq!(stats.telemetry_messages, 4);
        let mut pending = Vec::new();
        control
            .drain(Some(Kind::Sticks), |message| {
                pending.push(message);
                Ok(())
            })
            .unwrap();
        assert_eq!(
            pending,
            [Message::Sticks(SticksMessage {
                state_time: 6.,
                ..Default::default()
            })]
        );
    }
}
