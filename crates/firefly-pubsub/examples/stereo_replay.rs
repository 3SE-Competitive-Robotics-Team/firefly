//! Replay fixed (little-endian capture ns, 640×240 L8 pixels) records with stationary IMU.
use firefly_pubsub::{
    camera::{CAMERA_RIG_TOPIC, CAMERA_STEREO_TOPIC, CameraRig, STEREO_SIZE, StereoImagePublisher},
    event::TopicNotifier,
    imu::{IMU_SUBSCRIPTION, IMU_TOPIC, ImuMessage},
    node::create_node,
    publish::Publisher,
    subscriber::{Subscriber, SubscriberOptions},
    viz::{SCALAR_BUFFER_SIZE, SCALAR_TOPIC, ScalarMessage, VIZ_MAX_PUBLISHERS},
};
use std::time::{Duration, Instant};

fn main() -> Result<(), Box<dyn std::error::Error>> {
    let path = std::env::args_os().nth(1).ok_or("expected replay file")?;
    let data = std::fs::read(path)?;
    let (records, remainder) = data.as_chunks::<{ 8 + STEREO_SIZE }>();
    if !remainder.is_empty() {
        return Err("truncated replay".into());
    }
    let frames = records
        .iter()
        .map(|row| {
            let (stamp, pixels) = row.split_at(8);
            let stamp = u64::from_le_bytes(stamp.try_into()?);
            Ok((stamp, pixels.try_into()?))
        })
        .collect::<Result<Vec<(u64, &[u8; STEREO_SIZE])>, std::array::TryFromSliceError>>()?;
    let first = frames.first().ok_or("empty replay")?.0;
    let last = frames.last().ok_or("empty replay")?.0;
    let epoch = first
        .checked_sub(2_000_000_000)
        .ok_or("missing IMU preroll")?;
    if frames.windows(2).any(|pair| pair[0].0 >= pair[1].0) {
        return Err("unordered replay".into());
    }
    let node = create_node()?;
    let stereo = StereoImagePublisher::open(&node, CAMERA_STEREO_TOPIC, Some(2))?;
    let imu = Publisher::with_topic_and_buffer(
        &node,
        IMU_TOPIC,
        IMU_SUBSCRIPTION.service_max_buffer_size,
    )?;
    let notify = TopicNotifier::with_topic(&node, IMU_TOPIC)?;
    let rig = Publisher::retained(&node, CAMERA_RIG_TOPIC)?;
    rig.publish(CameraRig::nominal(false))?;
    let scalar = Subscriber::<ScalarMessage>::with_options(
        &node,
        SCALAR_TOPIC,
        SubscriberOptions {
            buffer_size: SCALAR_BUFFER_SIZE,
            service_max_buffer_size: Some(SCALAR_BUFFER_SIZE),
            max_publishers: Some(VIZ_MAX_PUBLISHERS),
        },
    )?;
    let start = Instant::now();
    let mut next_imu = epoch;
    let mut frame = 0;
    let mut ages = Vec::new();
    while next_imu <= last + 2_000_000_000 {
        let next = frames
            .get(frame)
            .map_or(next_imu, |entry| entry.0.min(next_imu));
        std::thread::sleep(Duration::from_nanos(next - epoch).saturating_sub(start.elapsed()));
        if next == next_imu {
            imu.publish(ImuMessage {
                timestamp: next as f64 * 1e-9,
                linear_acceleration_z: 9.81,
                ..Default::default()
            })?;
            notify.notify_sent_sample();
            next_imu += 1_250_000;
        }
        if let Some(&(stamp, pixels)) = frames.get(frame)
            && stamp == next
        {
            stereo.publish_packed(stamp as f64 * 1e-9, pixels)?;
            frame += 1;
        }
        while let Some(row) = scalar.receive()? {
            if row.entity.get(..row.entity_len as usize) == Some(b"rootslam/frame_processing_ms") {
                let stamp = (row.timestamp * 1e9).round() as u64;
                let age = start.elapsed().as_secs_f64() - (stamp - epoch) as f64 * 1e-9;
                ages.push((stamp, age * 1000.));
            }
        }
    }
    for (stamp, age) in ages {
        println!("age {stamp} {age:.6}");
    }
    Ok(())
}
