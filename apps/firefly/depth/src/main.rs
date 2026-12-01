mod events;
mod model;

use model::DepthModel;

use firefly_error::{Error, ErrorKind};
use firefly_pubsub::{
    camera::{
        CAMERA_STEREO_TOPIC, DEPTH_TOPIC, DepthImagePublisher, IMAGE_HEIGHT, IMAGE_SIZE,
        IMAGE_WIDTH, StereoImageMessage,
    },
    node::create_node,
    subscriber::{Received, Subscriber, SubscriberOptions},
    viz::{ScalarMessage, VizPublisher},
};
use std::time::{Duration, Instant};
const STEREO_DEPTH_HZ: u32 = 15;

#[derive(usage_rs::Cli)]
#[usage(bin = "depth")]
struct Arguments {}

/// Publish left-camera axial depths in (0, 5] metres and report the published centre pixel.
fn publish_depth(
    output: &DepthImagePublisher,
    stamp: f64,
    metres: &[f32],
) -> firefly_error::Result<f32> {
    let pixels: &[f32; IMAGE_SIZE] = metres.try_into().map_err(|error| {
        Error::caused_by(ErrorKind::InvalidData, "unexpected depth image size", error)
    })?;
    let valid_depth = |m| if m > 0. && m <= 5. { m } else { 0. };
    output.publish_mapped(stamp, 0, pixels, valid_depth)?;
    Ok(valid_depth(
        pixels[IMAGE_HEIGHT / 2 * IMAGE_WIDTH + IMAGE_WIDTH / 2],
    ))
}

struct StereoCamera {
    subscriber: Subscriber<StereoImageMessage>,
    cadence: DepthCadence,
}

/// Select one stereo pair per capture-time slot. A late pair consumes its slot and
/// every missed slot, while subsequent deadlines stay on the original 15 Hz clock.
#[derive(Default)]
struct DepthCadence {
    next: Option<f64>,
}

impl DepthCadence {
    fn admit(&mut self, stamp: f64) -> bool {
        let period = 1. / f64::from(STEREO_DEPTH_HZ);
        let deadline = self.next.unwrap_or(stamp);
        // The HIL capture clock reports whole milliseconds.
        let offset = stamp + 0.001_000_001 - deadline;
        if offset < 0. {
            return false;
        }
        let elapsed_slots = (offset / period).floor() + 1.;
        self.next = Some(deadline + elapsed_slots * period);
        true
    }
}
impl StereoCamera {
    fn open(node: &firefly_pubsub::node::IpcNode) -> firefly_error::Result<Self> {
        Ok(Self {
            subscriber: Subscriber::with_options(
                node,
                CAMERA_STEREO_TOPIC,
                SubscriberOptions {
                    buffer_size: 2,
                    service_max_buffer_size: Some(2),
                    max_publishers: Some(2),
                },
            )?,
            cadence: DepthCadence::default(),
        })
    }
    fn next(&mut self) -> firefly_error::Result<Option<Received<StereoImageMessage>>> {
        while let Some(sample) = self.subscriber.receive()? {
            let stamp = sample.timestamp;
            if stamp.is_finite() && stamp >= 0. && self.cadence.admit(stamp) {
                return Ok(Some(sample));
            }
        }
        Ok(None)
    }
}

fn main() -> std::process::ExitCode {
    firefly_error::report("depth", run_app())
}

fn run_app() -> firefly_error::Result<()> {
    Arguments::parse();
    firefly_observability::init();
    events::run(infer)
}

fn infer(port: &events::Worker) -> firefly_error::Result<()> {
    let node = create_node()?;
    let logs = firefly_observability::init_ipc(&node, "depth");
    let mut model = model::Model::open()?;
    let mut camera = StereoCamera::open(&node)?;
    let output = DepthImagePublisher::open(&node, DEPTH_TOPIC, None)?;
    let diagnostics = VizPublisher::new(&node)?;
    let mut next_report = Instant::now();
    let mut count = 0_u64;
    log::info!("Depth ready: packed stereo ZipDepth, 640x240 input, 320x240 output");
    while port.ready()? {
        let Some(mut sample) = camera.next()? else {
            continue;
        };
        while let Some(newer) = camera.next()? {
            sample = newer;
        }
        let frame = sample.payload();
        let span = sample.user_header().continue_span("depth-inference");
        let _parent = span.as_ref().map(fastrace::Span::set_local_parent);
        let started = Instant::now();
        let stamp = frame.timestamp;
        firefly_observability::set_sim_time(stamp);
        let center_depth = model.run(
            move |input| input.copy_from_slice(&sample.data),
            |metres| publish_depth(&output, stamp, metres),
        )?;
        count += 1;
        if Instant::now() >= next_report {
            let mut report = ScalarMessage::base(stamp, "depth/inference");
            report.scalars = [
                count as f64,
                started.elapsed().as_secs_f64() * 1000.,
                f64::from(center_depth),
                f64::from(cfg!(all(target_os = "linux", target_arch = "aarch64"))),
            ];
            report.scalar_count = 4;
            let _ = diagnostics.publish(report);
            firefly_observability::pump_log_ipc(&logs);
            next_report = Instant::now() + Duration::from_secs(1);
        }
    }
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;
    use firefly_pubsub::camera::DepthImageMessage;

    #[test]
    fn jitter_and_missing_slots_preserve_the_depth_clock() {
        let mut cadence = DepthCadence::default();
        let times = [
            0., 0.050, 0.100, 0.150, 0.150, 0.167, 0.200, 1.019, 1.020, 1.067,
        ];
        let admitted: Vec<_> = times.into_iter().filter(|&t| cadence.admit(t)).collect();
        assert_eq!(admitted, [0., 0.100, 0.150, 0.200, 1.019, 1.067]);
    }
    #[test]
    fn depth_publication_masks_out_of_range_pixels_before_ipc_and_diagnostics() {
        let node = create_node().unwrap();
        let topic = format!("Firefly/Test/InferredDepth/{}", std::process::id());
        let subscriber = Subscriber::<DepthImageMessage>::with_topic(&node, &topic).unwrap();
        let output = DepthImagePublisher::open(&node, &topic, None).unwrap();
        let input = [
            0.,
            -1.,
            f32::NAN,
            f32::NEG_INFINITY,
            f32::INFINITY,
            0.125,
            5.,
            5.0_f32.next_up(),
        ];
        let expected = [0., 0., 0., 0., 0., 0.125, 5., 0.];
        let error = publish_depth(&output, 1.25, &input).unwrap_err();
        assert_eq!(error.kind(), ErrorKind::InvalidData);
        assert!(subscriber.receive().unwrap().is_none());
        let mut pixels = vec![6.; IMAGE_SIZE];
        for row in pixels.as_chunks_mut::<IMAGE_WIDTH>().0 {
            row[..input.len()].copy_from_slice(&input);
        }
        let center_index = IMAGE_HEIGHT / 2 * IMAGE_WIDTH + IMAGE_WIDTH / 2;
        for (center_input, center_expected) in [(5., 5.), (6., 0.)] {
            pixels[center_index] = center_input;
            let center = publish_depth(&output, 1.25, &pixels).unwrap();
            let sample = subscriber.receive().unwrap().unwrap();
            assert_eq!(sample.timestamp, 1.25);
            assert_eq!(center, center_expected);
            assert_eq!(sample.data[center_index], center);
            for row in sample.data.as_chunks::<IMAGE_WIDTH>().0 {
                assert_eq!(row[..expected.len()], expected);
            }
        }
    }
}
