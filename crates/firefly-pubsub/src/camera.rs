//! 双目横向拼接为 [`STEREO_WIDTH`] × [`IMAGE_HEIGHT`]，单眼和深度使用
//! [`IMAGE_WIDTH`] × [`IMAGE_HEIGHT`]，下视使用
//! [`DOWN_WIDTH`] × [`DOWN_HEIGHT`]；订阅端按对应定长消息接收。

mod publisher;
pub use publisher::{DepthImagePublisher, DownImagePublisher, StereoImagePublisher};

use iceoryx2::prelude::*;

// Both views use the same IPC name and field layout. The publisher initializes
// the pixel array in its private slot before any subscriber can see it.
macro_rules! image_layout {
    ($(#[$attr:meta])* $vis:vis $name:ident, $wire:literal, $pixel:ty, $len:ident) => {
        $(#[$attr])*
        #[repr(C)]
        #[derive(Debug, Clone, Copy, ZeroCopySend)]
        #[type_name($wire)]
        $vis struct $name {
            pub timestamp: f64,
            pub sensor_id: i32,
            pub width: u32,
            pub height: u32,
            pub data: [$pixel; $len],
        }
    };
}

macro_rules! image_message {
    ($(#[$attr:meta])* $name:ident, $slot:ident, $wire:literal, $pixel:ty, $len:ident) => {
        image_layout!($(#[$attr])* pub $name, $wire, $pixel, $len);
        image_layout!($slot, $wire, std::mem::MaybeUninit<$pixel>, $len);
    };
}

pub const CAMERA_RIG_TOPIC: &str = "Firefly/CameraRig";

#[repr(C)]
#[derive(Clone, Copy, Debug, Default, PartialEq, ZeroCopySend)]
pub struct CameraCalibration {
    pub resolution: [u32; 2],
    /// fx, fy, cx, cy in pixel-center coordinates.
    pub intrinsics: [f64; 4],
    pub translation: [f64; 3],
    /// RDF optical frame to body.
    pub rotation_xyzw: [f64; 4],
}

#[repr(C)]
#[derive(Clone, Copy, Debug, Default, PartialEq, ZeroCopySend)]
#[type_name("FireflyCameraRig")]
pub struct CameraRig {
    pub left: CameraCalibration,
    pub right: CameraCalibration,
    /// All fields are zero when the capture source has no down camera.
    pub down: CameraCalibration,
}

impl CameraRig {
    /// Design geometry shared with online VIO. Optical poses map RDF into body FLU.
    #[must_use]
    pub fn nominal(with_down: bool) -> Self {
        use firefly_base::{FrameId, rig};

        let camera = |width, height, frame| {
            let mounting = rig::body_from_optical(frame);
            CameraCalibration {
                resolution: [width as u32, height as u32],
                intrinsics: rig::nominal_intrinsics(width, height),
                translation: mounting.isometry().translation.vector.into(),
                rotation_xyzw: mounting.isometry().rotation.coords.into(),
            }
        };
        Self {
            left: camera(IMAGE_WIDTH, IMAGE_HEIGHT, FrameId::LEFT_CAMERA),
            right: camera(IMAGE_WIDTH, IMAGE_HEIGHT, FrameId::RIGHT_CAMERA),
            down: if with_down {
                camera(DOWN_WIDTH, DOWN_HEIGHT, FrameId::DOWN_CAMERA)
            } else {
                CameraCalibration::default()
            },
        }
    }
}

pub const IMAGE_WIDTH: usize = 320;
pub const IMAGE_HEIGHT: usize = 240;
pub const IMAGE_SIZE: usize = IMAGE_WIDTH * IMAGE_HEIGHT;
pub const STEREO_WIDTH: usize = 2 * IMAGE_WIDTH;
pub const STEREO_SIZE: usize = STEREO_WIDTH * IMAGE_HEIGHT;
pub const CAMERA_STEREO_TOPIC: &str = "Firefly/CameraStereo";

/// A complete stereo pair with a shared capture timestamp. Each row stores left then right.
#[repr(C)]
#[derive(Debug, Clone, Copy, ZeroCopySend)]
#[type_name("FireflyStereoImageMessage")]
pub struct StereoImageMessage {
    pub timestamp: f64,
    pub data: [u8; STEREO_SIZE],
}

impl Default for StereoImageMessage {
    #[expect(clippy::large_stack_arrays, reason = "fixed-size camera IPC layout")]
    fn default() -> Self {
        Self {
            timestamp: 0.,
            data: [0; STEREO_SIZE],
        }
    }
}

#[repr(C)]
#[derive(Debug, ZeroCopySend)]
#[type_name("FireflyStereoImageMessage")]
struct StereoSlot {
    timestamp: f64,
    data: [std::mem::MaybeUninit<u8>; STEREO_SIZE],
}

impl StereoImageMessage {
    /// Copy both eyes into contiguous 320 × 240 planes in row-major order.
    pub fn copy_planes(&self, left: &mut [u8; IMAGE_SIZE], right: &mut [u8; IMAGE_SIZE]) {
        let (left_rows, _) = left.as_chunks_mut::<IMAGE_WIDTH>();
        let (right_rows, _) = right.as_chunks_mut::<IMAGE_WIDTH>();
        for ((dst_left, dst_right), row) in left_rows
            .iter_mut()
            .zip(right_rows)
            .zip(self.data.as_chunks::<STEREO_WIDTH>().0)
        {
            let (src_left, src_right) = row.split_at(IMAGE_WIDTH);
            dst_left.copy_from_slice(src_left);
            dst_right.copy_from_slice(src_right);
        }
    }
}

pub const DOWN_WIDTH: usize = 352;
pub const DOWN_HEIGHT: usize = 288;
pub const DOWN_SIZE: usize = DOWN_WIDTH * DOWN_HEIGHT;
pub const CAMERA_DOWN_TOPIC: &str = "Firefly/CameraDown";
/// 下视相机保留 id；2 为现有深度源。
pub const DOWN_SENSOR_ID: i32 = 3;

image_message!(
    /// Downward monochrome frame in row-major order.
    DownImageMessage,
    DownSlot,
    "FireflyDownImageMessage",
    u8,
    DOWN_SIZE
);

impl Default for DownImageMessage {
    #[allow(clippy::large_stack_arrays)]
    fn default() -> Self {
        Self {
            timestamp: -1.0,
            sensor_id: DOWN_SENSOR_ID,
            width: DOWN_WIDTH as u32,
            height: DOWN_HEIGHT as u32,
            data: [0; DOWN_SIZE],
        }
    }
}

pub const DEPTH_TOPIC: &str = "Firefly/Depth";

image_message!(
    /// Axial depth in metres, in row-major left-camera pixel order.
    DepthImageMessage,
    DepthSlot,
    "FireflyDepthImageMessage",
    f32,
    IMAGE_SIZE
);

impl DepthImageMessage {
    /// Append the row-major F32 pixel bits in little-endian order.
    pub fn append_le_pixels(&self, bytes: &mut Vec<u8>) {
        #[cfg(target_endian = "little")]
        bytes.extend_from_slice(bytemuck::cast_slice(&self.data));
        #[cfg(target_endian = "big")]
        bytes.extend(self.data.iter().flat_map(|value| value.to_le_bytes()));
    }
}

impl Default for DepthImageMessage {
    #[allow(clippy::large_stack_arrays)]
    fn default() -> Self {
        Self {
            timestamp: -1.0,
            sensor_id: 0,
            width: 0,
            height: 0,
            data: [0.0; IMAGE_SIZE],
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn stereo_publications_deliver_one_complete_row_major_image_and_notification() {
        use crate::{event::TopicListener, node::create_node, subscriber::Subscriber};
        let node = create_node().unwrap();
        let topic = format!("Firefly/Test/StereoEvents/{}", std::process::id());
        let events = TopicListener::with_topic(&node, &topic).unwrap();
        let subscriber = Subscriber::<StereoImageMessage>::with_topic(&node, &topic).unwrap();
        let publisher = StereoImagePublisher::open(&node, &topic, None).unwrap();
        assert_eq!(events.drain().unwrap(), 0);
        let left: Vec<_> = (0..IMAGE_SIZE)
            .map(|i| u8::try_from(i % 251).unwrap())
            .collect();
        let right: Vec<_> = (0..IMAGE_SIZE)
            .map(|i| 255 - u8::try_from(i % 241).unwrap())
            .collect();
        publisher
            .publish_planes(
                1.,
                left.as_slice().try_into().unwrap(),
                right.as_slice().try_into().unwrap(),
            )
            .unwrap();
        assert_eq!(events.drain().unwrap(), 1);
        let pair = subscriber.receive().unwrap().unwrap();
        let mut packed = Box::<StereoImageMessage>::default();
        packed.data.copy_from_slice(&pair.data);
        assert_eq!(pair.timestamp, 1.);
        for (y, row) in packed.data.as_chunks::<STEREO_WIDTH>().0.iter().enumerate() {
            let range = y * IMAGE_WIDTH..(y + 1) * IMAGE_WIDTH;
            assert_eq!(&row[..IMAGE_WIDTH], &left[range.clone()]);
            assert_eq!(&row[IMAGE_WIDTH..], &right[range]);
        }
        drop(pair);
        assert!(subscriber.receive().unwrap().is_none());

        publisher.publish_packed(2., &packed.data).unwrap();
        assert_eq!(events.drain().unwrap(), 1);
        let pair = subscriber.receive().unwrap().unwrap();
        assert_eq!(pair.timestamp, 2.);
        let mut copied_left = vec![0; IMAGE_SIZE];
        let mut copied_right = vec![0; IMAGE_SIZE];
        pair.copy_planes(
            copied_left.as_mut_slice().try_into().unwrap(),
            copied_right.as_mut_slice().try_into().unwrap(),
        );
        assert_eq!(copied_left, left);
        assert_eq!(copied_right, right);
        drop(pair);
        assert!(subscriber.receive().unwrap().is_none());
        let stride = STEREO_WIDTH * 2 + 8;
        let mut yuyv = vec![173; stride * IMAGE_HEIGHT - 8];
        for (row, pixels) in yuyv
            .chunks_mut(stride)
            .zip(packed.data.as_chunks::<STEREO_WIDTH>().0)
        {
            for (pair, y) in row.as_chunks_mut::<2>().0.iter_mut().zip(pixels) {
                pair[0] = *y;
            }
        }
        assert!(
            publisher
                .publish_yuyv(3., &yuyv[..yuyv.len() - 1], stride)
                .is_err()
        );
        assert!(
            publisher
                .publish_yuyv(3., &yuyv, STEREO_WIDTH * 2 - 1)
                .is_err()
        );
        assert_eq!(events.drain().unwrap(), 0);
        publisher.publish_yuyv(3., &yuyv, stride).unwrap();
        assert_eq!(events.drain().unwrap(), 1);
        let received = subscriber.receive().unwrap().unwrap();
        assert_eq!(received.timestamp, 3.);
        assert_eq!(received.data.as_slice(), packed.data.as_slice());
        assert_eq!(std::mem::size_of::<StereoImageMessage>(), 153_608);
        assert_eq!(std::mem::offset_of!(StereoImageMessage, data), 8);
        assert_eq!(std::mem::size_of::<StereoSlot>(), 153_608);
        assert_eq!(std::mem::offset_of!(StereoSlot, data), 8);
    }

    #[test]
    fn partial_depth_images_are_discarded_and_the_next_loan_is_complete() {
        use crate::{node::create_node, subscriber::Subscriber};
        let node = create_node().unwrap();
        let topic = format!("Firefly/Test/DepthPixels/{}", std::process::id());
        let subscriber = Subscriber::<DepthImageMessage>::with_topic(&node, &topic).unwrap();
        let publisher = DepthImagePublisher::open(&node, &topic, None).unwrap();
        for n in [IMAGE_SIZE - 1, IMAGE_SIZE + 1] {
            assert!(
                publisher
                    .publish_pixels(1., 0, std::iter::repeat_n(1., n))
                    .is_err()
            );
            assert!(subscriber.receive().unwrap().is_none());
        }
        let pixels = (0..IMAGE_SIZE).map(|i| f32::from_bits(i as u32));
        publisher.publish_pixels(2., 0, pixels.clone()).unwrap();
        let sample = subscriber.receive().unwrap().unwrap();
        assert_eq!(
            (sample.timestamp, sample.width, sample.height),
            (2., IMAGE_WIDTH as u32, IMAGE_HEIGHT as u32)
        );
        assert!(
            sample
                .data
                .iter()
                .zip(pixels)
                .all(|(a, b)| a.to_bits() == b.to_bits())
        );
    }

    #[test]
    fn mapped_depth_reaches_the_subscriber_in_image_order() {
        use crate::{node::create_node, subscriber::Subscriber};
        let node = create_node().unwrap();
        let topic = format!("Firefly/Test/MappedDepth/{}", std::process::id());
        let subscriber = Subscriber::<DepthImageMessage>::with_topic(&node, &topic).unwrap();
        let publisher = DepthImagePublisher::open(&node, &topic, None).unwrap();
        let pixels: Vec<_> = (0..IMAGE_SIZE).map(|index| index as f32).collect();
        let source = pixels.as_slice().try_into().unwrap();
        publisher
            .publish_mapped(3., 0, source, |pixel| pixel + 1.)
            .unwrap();
        let sample = subscriber.receive().unwrap().unwrap();
        assert_eq!(
            (
                sample.timestamp,
                sample.sensor_id,
                sample.width,
                sample.height
            ),
            (3., 0, IMAGE_WIDTH as u32, IMAGE_HEIGHT as u32)
        );
        assert!(
            sample
                .data
                .iter()
                .enumerate()
                .all(|(i, v)| *v == i as f32 + 1.)
        );
    }

    #[test]
    fn down_image_has_cif_layout_and_independent_sensor_identity() {
        let message = DownImageMessage::default();
        assert_eq!(std::mem::size_of::<DownImageMessage>(), 101_400);
        assert_eq!(std::mem::offset_of!(DownImageMessage, data), 20);
        assert_eq!(
            (message.width, message.height, message.sensor_id),
            (352, 288, 3)
        );
        assert_eq!(message.data.len(), 101_376);
    }

    #[test]
    fn depth_image_is_plain_old_data() {
        let m = DepthImageMessage::default();
        assert_eq!(std::mem::size_of::<DepthImageMessage>(), 307_224);
        assert!(m.data.iter().all(|&v| v == 0.0));
    }
}

/// Selects the first available frame in each window measured from capture-clock zero.
#[derive(Default)]
pub struct CaptureSlots<const HZ: u32> {
    last: Option<f64>,
}

impl<const HZ: u32> CaptureSlots<HZ> {
    pub fn admit(&mut self, timestamp: f64) -> bool {
        const { assert!(HZ > 0) };
        let slot = (timestamp * f64::from(HZ)).floor();
        if !slot.is_finite() || timestamp < 0. || self.last.is_some_and(|last| slot <= last) {
            return false;
        }
        self.last = Some(slot);
        true
    }
}

/// 采集时间域的节拍；容纳 1ms 测量时钟量化，保留相位并跳过停顿后的积压拍。
#[derive(Default)]
pub struct FrameCadence {
    schedule: Option<FrameSchedule>,
}

struct FrameSchedule {
    last: f64,
    next: f64,
    period: f64,
}

impl FrameCadence {
    pub fn admit(&mut self, timestamp: f64, rate: u32) -> bool {
        self.admit_period(timestamp, 1. / f64::from(rate))
    }

    pub fn admit_period(&mut self, timestamp: f64, period: f64) -> bool {
        if !period.is_finite() || period <= 0. || !timestamp.is_finite() {
            return false;
        }
        let Some(schedule) = &mut self.schedule else {
            self.schedule = Some(FrameSchedule {
                last: timestamp,
                next: timestamp + period,
                period,
            });
            return true;
        };
        if schedule.period != period {
            schedule.next = schedule.last + period;
            schedule.period = period;
        }
        let quantum = 0.001 + 1e-9;
        if timestamp + quantum < schedule.next
            || timestamp <= schedule.last
            || timestamp - schedule.last + quantum < period
        {
            return false;
        }
        schedule.last = timestamp;
        schedule.next += period;
        if schedule.next <= timestamp {
            schedule.next = timestamp + period;
        }
        true
    }
}

#[cfg(test)]
mod cadence_tests {
    use super::{CaptureSlots, FrameCadence};

    #[test]
    fn nested_capture_windows_select_the_same_original_frames() {
        let mut direct = CaptureSlots::<15>::default();
        let mut camera = CaptureSlots::<30>::default();
        let mut depth = CaptureSlots::<15>::default();
        let times = [
            f64::NAN,
            -0.1,
            f64::INFINITY,
            0.031,
            0.042,
            0.066,
            0.067,
            0.067,
            0.05,
            0.099,
            0.132,
            0.134,
            1.130,
            1.131,
            1.134,
        ];
        let selected: Vec<_> = times.into_iter().filter(|&t| direct.admit(t)).collect();
        let cascaded: Vec<_> = times
            .into_iter()
            .filter(|&t| camera.admit(t) && depth.admit(t))
            .collect();
        assert_eq!(selected, [0.031, 0.067, 0.134, 1.130, 1.134]);
        assert_eq!(cascaded, selected);
    }
    #[test]
    fn cadence_caps_30_hz_source_at_15_without_catchup() {
        let mut cadence = FrameCadence::default();
        assert_eq!(
            (0..300)
                .filter(|i| cadence.admit(f64::from(*i) / 30., 15))
                .count(),
            150
        );
        assert!(!cadence.admit(0., 15));
        assert!(cadence.admit(100., 15));
        assert!(!cadence.admit(100., 15));
    }

    #[test]
    fn rate_change_reschedules_from_last_admitted_frame() {
        let mut cadence = FrameCadence::default();
        assert!(!cadence.admit(f64::NAN, 30));
        assert!(!cadence.admit(0., 0));
        assert!(cadence.admit(1., 30));
        assert!(!cadence.admit(1.04, 10));
        assert!(cadence.admit(1.1, 10));
        assert!(cadence.admit(1.15, 20));
    }

    #[test]
    fn millisecond_capture_clock_preserves_15_and_30_fps() {
        for rate in [15, 30] {
            let mut cadence = FrameCadence::default();
            let count = (0..600)
                .filter(|i| {
                    let timestamp = (f64::from(*i) / 30. * 1000.).round() / 1000.;
                    cadence.admit(timestamp, rate)
                })
                .count();
            assert_eq!(count, rate as usize * 20);
        }
        let mut cadence = FrameCadence::default();
        let count = (0..6000)
            .filter(|i| cadence.admit(f64::from(*i) / 300., 15))
            .count();
        assert!(count <= 300, "fast sources obey the same long-term rate");
    }
}
