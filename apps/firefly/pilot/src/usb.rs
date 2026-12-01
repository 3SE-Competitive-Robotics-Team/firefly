use crate::{RUNNING, matrix, matrix_status};
use firefly_pubsub::sticks::{STICKS_BUFFER_SIZE, STICKS_TOPIC, SticksMessage};
use firefly_pubsub::subscriber::Subscriber;

use firefly_pubsub::attitude::{FC_ATTITUDE_BUFFER_SIZE, FC_ATTITUDE_TOPIC, FcAttitudeMessage};
use firefly_pubsub::event::TopicNotifier;
use firefly_pubsub::imu::{IMU_SUBSCRIPTION, IMU_TOPIC, ImuMessage};
use firefly_pubsub::node::create_node;
use firefly_pubsub::publish::Publisher;
use iceoryx2_bb_posix::clock::{ClockType, Time};
use rustix::termios::{self, OptionalActions, SpecialCodeIndex};

use std::fs::OpenOptions;
use std::io::{self, Read, Write};
use std::path::Path;
use std::sync::atomic::Ordering;
use std::thread;
use std::time::{Duration, Instant};

enum ImuStream {
    Waiting { since: Instant },
    Receiving { last_frame: Instant },
}

impl ImuStream {
    fn stalled(&self) -> bool {
        let since = match self {
            Self::Waiting { since } => since,
            Self::Receiving { last_frame } => last_frame,
        };
        since.elapsed() > Duration::from_secs(2)
    }
}

fn handshake(port: &mut std::fs::File, scratch: &mut [u8], buffer: &mut Vec<u8>) -> io::Result<()> {
    port.write_all(matrix::ENTER)?;
    let start = Instant::now();
    loop {
        let n = port.read(scratch)?;
        buffer.extend_from_slice(&scratch[..n]);
        if let Some(end) = matrix::ack_end(buffer)? {
            buffer.drain(..end);
            return Ok(());
        }
        let consumed = buffer.len().saturating_sub(matrix::ACK.len() - 1);
        buffer.drain(..consumed);
        if start.elapsed() > Duration::from_secs(2) || !RUNNING.load(Ordering::Relaxed) {
            return Err(io::Error::new(
                io::ErrorKind::TimedOut,
                "Matrix handshake timed out",
            ));
        }
    }
}

fn session(
    device: &Path,
    sticks: &Subscriber<SticksMessage>,
    status: &std::sync::mpsc::SyncSender<matrix_status::Snapshot>,
    mut publish: impl FnMut(ImuMessage) -> io::Result<()>,
    mut publish_attitude: impl FnMut(FcAttitudeMessage) -> io::Result<()>,
) -> io::Result<()> {
    let mut port = OpenOptions::new().read(true).write(true).open(device)?;
    termios::ioctl_tiocexcl(&port)?;
    let mut mode = termios::tcgetattr(&port)?;
    mode.make_raw();
    mode.special_codes[SpecialCodeIndex::VMIN] = 0;
    mode.special_codes[SpecialCodeIndex::VTIME] = 1;
    termios::tcsetattr(&port, OptionalActions::Flush, &mode)?;
    let mut scratch = [0; 2048];
    let mut buffer = Vec::with_capacity(scratch.len() + matrix::STATUS_BYTES);
    handshake(&mut port, &mut scratch, &mut buffer)?;
    let mut clock = matrix::SampleClock::default();
    let mut samples = Vec::with_capacity(scratch.len() / 20 + 1);
    let mut snapshots = Vec::with_capacity(scratch.len() / matrix::STATUS_BYTES + 1);
    let mut attitudes = Vec::with_capacity(scratch.len() / matrix::ATTITUDE_FRAME_BYTES + 1);
    let mut attitude_sequence = 0u64;
    let mut imu = ImuStream::Waiting {
        since: Instant::now(),
    };
    let mut heartbeat = Instant::now();
    let session_start = monotonic_seconds()?;
    let session_id = session_start.to_bits().max(1);
    let mut last_sent = session_start;
    let mut next_command = Instant::now();
    let mut commands = 0u64;
    log::info!("Matrix USB session ready");
    while RUNNING.load(Ordering::Relaxed) {
        if Instant::now() >= heartbeat {
            port.write_all(matrix::HEARTBEAT)?;
            heartbeat = Instant::now() + Duration::from_millis(250);
        }
        if Instant::now() >= next_command {
            let mut command = None;
            while let Some(sample) = sticks.receive().map_err(io::Error::other)? {
                if sample.valid() && sample.state_time > last_sent {
                    command = Some(*sample);
                }
            }
            if let Some(value) = command
                && matches!(imu, ImuStream::Receiving { .. })
                && (0.0..0.1).contains(&(monotonic_seconds()? - value.state_time))
            {
                port.write_all(&matrix::control(value.channels))?;
                last_sent = value.state_time;
                commands += 1;
            }
            next_command = Instant::now() + Duration::from_millis(20);
        }
        matrix::decode(&mut buffer, &mut samples, &mut snapshots, &mut attitudes);
        if let Some(newest) = samples.last() {
            let tick = newest.tick;
            let arrival = monotonic_seconds()?;
            for sample in samples.drain(..) {
                let age = f64::from(tick.wrapping_sub(sample.tick)) * 1e-6;
                publish(sample.message(clock.align(sample.tick, arrival - age)?))?;
            }
            imu = ImuStream::Receiving {
                last_frame: Instant::now(),
            };
        }
        for attitude in attitudes.drain(..) {
            if let Some(stamp) = clock.capture_time(attitude.tick) {
                publish_attitude(attitude.message(stamp, session_id, attitude_sequence))?;
                attitude_sequence = attitude_sequence.wrapping_add(1);
            }
        }
        if !snapshots.is_empty() {
            let arrival = monotonic_seconds()?;
            for frame in snapshots.drain(..) {
                let tick = u32::from_le_bytes([frame[2], frame[3], frame[4], frame[5]]);
                let stamp = clock.status_time(tick, arrival);
                let _ = status.try_send(matrix_status::Snapshot { stamp, frame });
            }
        }
        if imu.stalled() {
            return Err(io::Error::new(
                io::ErrorKind::TimedOut,
                "Matrix IMU stream stalled",
            ));
        }
        match port.read(&mut scratch) {
            Ok(n) => buffer.extend_from_slice(&scratch[..n]),
            Err(e) if e.kind() == io::ErrorKind::Interrupted => {}
            Err(e) => return Err(e),
        }
    }
    log::info!("Matrix session closed: {commands} stick frames sent");
    Ok(())
}

fn monotonic_seconds() -> io::Result<f64> {
    Time::now_with_clock(ClockType::Monotonic)
        .map(|t| t.as_duration().as_secs_f64())
        .map_err(io::Error::other)
}

pub fn run(device: &Path) -> firefly_error::Result<()> {
    let node = create_node()?;
    let sticks = Subscriber::with_topic_and_buffer(&node, STICKS_TOPIC, STICKS_BUFFER_SIZE)?;
    let publisher = Publisher::with_topic_and_buffer(
        &node,
        IMU_TOPIC,
        IMU_SUBSCRIPTION.service_max_buffer_size,
    )?;
    let notify = TopicNotifier::with_topic(&node, IMU_TOPIC)?;
    let attitude_publisher = Publisher::<FcAttitudeMessage>::with_topic_buffer_publishers(
        &node,
        FC_ATTITUDE_TOPIC,
        Some(FC_ATTITUDE_BUFFER_SIZE),
        Some(1),
    )?;
    let (status, receiver) = std::sync::mpsc::sync_channel(2);
    let worker = thread::Builder::new()
        .name("matrix-status".into())
        .spawn(move || {
            matrix_status::run(&receiver);
        });
    if let Err(error) = &worker {
        log::warn!("Matrix telemetry worker unavailable: {error}");
    }
    while RUNNING.load(Ordering::Relaxed) {
        if let Err(error) = session(
            device,
            &sticks,
            &status,
            |msg| {
                publisher.publish(msg).map_err(io::Error::other)?;
                notify.notify_sent_sample();
                Ok(())
            },
            |msg| {
                attitude_publisher
                    .publish(msg)
                    .map(|_| ())
                    .map_err(io::Error::other)
            },
        ) {
            log::warn!("{}: {error}", device.display());
            thread::sleep(Duration::from_millis(1250));
        }
    }
    drop(status);
    if let Ok(handle) = worker
        && handle.join().is_err()
    {
        log::warn!("Matrix telemetry worker panicked");
    }
    Ok(())
}
