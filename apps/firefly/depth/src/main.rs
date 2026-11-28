mod events;
#[cfg_attr(all(target_os = "linux", target_arch = "aarch64"), path = "board.rs")]
#[cfg_attr(
    not(all(target_os = "linux", target_arch = "aarch64")),
    path = "sil.rs"
)]
mod model;

use firefly_pubsub::{
    camera::{
        CAMERA_LEFT_TOPIC, CAMERA_RIGHT_TOPIC, DEPTH_TOPIC, DepthImagePublisher, GrayImageMessage,
        IMAGE_HEIGHT, IMAGE_WIDTH,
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

type Image = Received<GrayImageMessage>;

/// Publish left-camera axial depths in (0, 5] metres and report the published centre pixel.
fn publish_depth(
    output: &DepthImagePublisher,
    stamp: f64,
    row: impl Fn(usize) -> [f32; IMAGE_WIDTH],
) -> firefly_error::Result<f32> {
    let mut center = 0.;
    output.publish_rows(stamp, 0, |y| {
        let pixels = row(y).map(|m| if m > 0. && m <= 5. { m } else { 0. });
        if y == IMAGE_HEIGHT / 2 {
            center = pixels[IMAGE_WIDTH / 2];
        }
        pixels
    })?;
    Ok(center)
}

struct Cameras {
    eyes: [Subscriber<GrayImageMessage>; 2],
    pending: [Option<Image>; 2],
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
impl Cameras {
    fn open(node: &firefly_pubsub::node::IpcNode) -> firefly_error::Result<Self> {
        let subscribe = |topic| {
            Subscriber::<GrayImageMessage>::with_options(
                node,
                topic,
                SubscriberOptions {
                    // Stereo arrivals can straddle the previous pair's inference.
                    buffer_size: 2,
                    service_max_buffer_size: Some(2),
                    max_publishers: Some(2),
                },
            )
        };
        Ok(Self {
            eyes: [
                subscribe(CAMERA_LEFT_TOPIC)?,
                subscribe(CAMERA_RIGHT_TOPIC)?,
            ],
            pending: [None, None],
            cadence: DepthCadence::default(),
        })
    }
    fn next(&mut self) -> firefly_error::Result<Option<(Image, Image)>> {
        loop {
            for (eye, receiver) in self.eyes.iter().enumerate() {
                while self.pending[eye].is_none() {
                    let Some(sample) = receiver.receive()? else {
                        break;
                    };
                    self.pending[eye] = Some(sample).filter(|s| {
                        let f = s.payload();
                        f.sensor_id == i32::from(eye != 0)
                            && f.width as usize == IMAGE_WIDTH
                            && f.height as usize == IMAGE_HEIGHT
                            && f.timestamp.is_finite()
                            && f.timestamp >= 0.
                    });
                }
            }
            let [Some(l), Some(r)] = &self.pending else {
                return Ok(None);
            };
            let stamp = l.payload().timestamp;
            match stamp.total_cmp(&r.payload().timestamp) {
                std::cmp::Ordering::Less => {
                    self.pending[0] = None;
                    continue;
                }
                std::cmp::Ordering::Greater => {
                    self.pending[1] = None;
                    continue;
                }
                std::cmp::Ordering::Equal => {}
            }
            if !self.cadence.admit(stamp) {
                self.pending = [None, None];
                continue;
            }
            let [left, right] = std::mem::take(&mut self.pending);
            return Ok(left.zip(right));
        }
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
    let mut cameras = Cameras::open(&node)?;
    let output = DepthImagePublisher::open(&node, DEPTH_TOPIC, None)?;
    let diagnostics = VizPublisher::new(&node)?;
    let mut next_report = Instant::now();
    let mut count = 0_u64;
    log::info!("Depth ready: metric stereo ZipDepth, 320x240");
    while port.ready()? {
        let Some(mut pair) = cameras.next()? else {
            continue;
        };
        while let Some(newer) = cameras.next()? {
            pair = newer;
        }
        let (sample, right) = pair;
        let frame = sample.payload();
        let span = sample.user_header().continue_span("depth-inference");
        let _parent = span.as_ref().map(fastrace::Span::set_local_parent);
        let started = Instant::now();
        let stamp = frame.timestamp;
        firefly_observability::set_sim_time(stamp);
        let center_depth = model.run(&frame.data, &right.payload().data, |metres| {
            let (rows, _) = metres.as_chunks::<IMAGE_WIDTH>();
            publish_depth(&output, stamp, |y| rows[y])
        })?;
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
        for (center_input, center_expected) in [(5., 5.), (6., 0.)] {
            let center = publish_depth(&output, 1.25, |y| {
                let mut row = [6.; IMAGE_WIDTH];
                row[..input.len()].copy_from_slice(&input);
                if y == IMAGE_HEIGHT / 2 {
                    row[IMAGE_WIDTH / 2] = center_input;
                }
                row
            })
            .unwrap();
            let sample = subscriber.receive().unwrap().unwrap();
            assert_eq!(sample.timestamp, 1.25);
            assert_eq!(center, center_expected);
            assert_eq!(
                sample.data[IMAGE_WIDTH * (IMAGE_HEIGHT / 2) + IMAGE_WIDTH / 2],
                center
            );
            for row in sample.data.as_chunks::<IMAGE_WIDTH>().0 {
                assert_eq!(row[..expected.len()], expected);
            }
        }
    }
}
