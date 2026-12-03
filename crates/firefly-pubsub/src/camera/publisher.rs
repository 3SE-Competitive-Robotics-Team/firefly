use super::{
    DOWN_HEIGHT, DOWN_WIDTH, DepthSlot, DownSlot, IMAGE_HEIGHT, IMAGE_SIZE, IMAGE_WIDTH,
    STEREO_SIZE, STEREO_WIDTH, StereoSlot,
};
use crate::{node::IpcNode, publish::Publisher, trace::TraceContext};
use firefly_error::{Error, ErrorKind, Result};
use std::mem::MaybeUninit;

// The private writer view and the reader share the same C wire layout. Keeping the
// slot private makes publishing a partially initialized image impossible through this API.
macro_rules! image_publisher {
    ($publisher:ident, $slot:ident, $pixel:ty, $w:ident, $h:ident, $notify:expr) => {
        impl Default for $slot {
            #[expect(
                clippy::large_stack_arrays,
                reason = "fixed IPC layout with uninitialized pixel storage"
            )]
            fn default() -> Self {
                Self {
                    timestamp: 0.,
                    sensor_id: 0,
                    width: $w as u32,
                    height: $h as u32,
                    data: [MaybeUninit::uninit(); $w * $h],
                }
            }
        }
        /// Publishes complete row-major images directly into shared memory.
        pub struct $publisher(Publisher<$slot>);
        impl $publisher {
            /// # Errors
            /// Returns IPC service or publisher creation errors.
            pub fn open(node: &IpcNode, topic: &str, buffer: Option<usize>) -> Result<Self> {
                let publisher = Publisher::with_topic_and_buffer(node, topic, buffer)?;
                Ok(Self(if $notify {
                    publisher.notify_on_send(node, topic)?
                } else {
                    publisher
                }))
            }
            /// # Errors
            /// A short or oversized image is discarded. Propagates IPC errors.
            pub fn publish_pixels(
                &self,
                timestamp: f64,
                sensor_id: i32,
                pixels: impl IntoIterator<Item = $pixel>,
            ) -> Result<TraceContext> {
                self.0.try_publish_with(|sample| {
                    sample.timestamp = timestamp;
                    sample.sensor_id = sensor_id;
                    let mut iter = pixels.into_iter();
                    for slot in &mut sample.data {
                        slot.write(iter.next().ok_or_else(|| {
                            Error::new(ErrorKind::InvalidData, "incomplete camera image")
                        })?);
                    }
                    if iter.next().is_some() {
                        return Err(Error::new(ErrorKind::InvalidData, "oversized camera image"));
                    }
                    Ok(())
                })
            }
        }
    };
}
image_publisher!(
    DownImagePublisher,
    DownSlot,
    u8,
    DOWN_WIDTH,
    DOWN_HEIGHT,
    false
);
image_publisher!(
    DepthImagePublisher,
    DepthSlot,
    f32,
    IMAGE_WIDTH,
    IMAGE_HEIGHT,
    true
);

impl DepthImagePublisher {
    /// Transform a complete depth image directly into its shared-memory loan.
    /// # Errors
    /// Propagates IPC loan and publication failures.
    pub fn publish_mapped(
        &self,
        timestamp: f64,
        sensor_id: i32,
        source: &[f32; IMAGE_SIZE],
        transform: impl Fn(f32) -> f32,
    ) -> Result<TraceContext> {
        self.0.try_publish_with(|sample| {
            sample.timestamp = timestamp;
            sample.sensor_id = sensor_id;
            for (dst, &pixel) in sample.data.iter_mut().zip(source) {
                dst.write(transform(pixel));
            }
            Ok(())
        })
    }
}

impl Default for StereoSlot {
    #[expect(
        clippy::large_stack_arrays,
        reason = "fixed IPC layout with uninitialized pixel storage"
    )]
    fn default() -> Self {
        Self {
            timestamp: 0.,
            data: [MaybeUninit::uninit(); STEREO_SIZE],
        }
    }
}

/// Publishes a complete stereo pair in a single loan and then signals the topic.
pub struct StereoImagePublisher(Publisher<StereoSlot>);

impl StereoImagePublisher {
    /// # Errors
    /// Returns IPC service or publisher creation errors.
    pub fn open(node: &IpcNode, topic: &str, buffer: Option<usize>) -> Result<Self> {
        let publisher = Publisher::with_topic_buffer_publishers(node, topic, buffer, Some(2))?;
        Ok(Self(publisher.notify_on_send(node, topic)?))
    }

    /// Publish an already packed 640 × 240 image.
    /// # Errors
    /// Propagates IPC loan and publication failures.
    pub fn publish_packed(
        &self,
        timestamp: f64,
        pixels: &[u8; STEREO_SIZE],
    ) -> Result<TraceContext> {
        self.0.try_publish_with(|sample| {
            sample.timestamp = timestamp;
            sample.data.write_copy_of_slice(pixels);
            Ok(())
        })
    }

    /// Extract the luminance of a packed YUYV stereo frame into the shared-memory loan.
    /// Row padding, including optional padding after the last row, is skipped.
    ///
    /// # Errors
    /// Rejects an undersized stride or truncated frame. Propagates IPC errors.
    pub fn publish_yuyv(
        &self,
        timestamp: f64,
        bytes: &[u8],
        stride: usize,
    ) -> Result<TraceContext> {
        const ROW_BYTES: usize = STEREO_WIDTH * 2;
        let required = stride
            .checked_mul(IMAGE_HEIGHT - 1)
            .and_then(|offset| offset.checked_add(ROW_BYTES));
        if stride < ROW_BYTES || required.is_none_or(|size| bytes.len() < size) {
            return Err(Error::new(
                ErrorKind::InvalidData,
                "incomplete packed YUYV stereo frame",
            ));
        }
        self.0.try_publish_with(|sample| {
            sample.timestamp = timestamp;
            for (row, output) in bytes
                .chunks(stride)
                .zip(sample.data.as_chunks_mut::<STEREO_WIDTH>().0)
            {
                for (pixel, pair) in output.iter_mut().zip(row[..ROW_BYTES].as_chunks::<2>().0) {
                    pixel.write(pair[0]);
                }
            }
            Ok(())
        })
    }

    /// Pack the left and right 320 × 240 planes directly into the shared-memory loan.
    /// # Errors
    /// Propagates IPC loan and publication failures.
    pub fn publish_planes(
        &self,
        timestamp: f64,
        left: &[u8; IMAGE_SIZE],
        right: &[u8; IMAGE_SIZE],
    ) -> Result<TraceContext> {
        self.0.try_publish_with(|sample| {
            sample.timestamp = timestamp;
            let (left_rows, _) = left.as_chunks::<IMAGE_WIDTH>();
            let (right_rows, _) = right.as_chunks::<IMAGE_WIDTH>();
            let (output, _) = sample.data.as_chunks_mut::<STEREO_WIDTH>();
            for ((left, right), row) in left_rows.iter().zip(right_rows).zip(output) {
                let (dst_left, dst_right) = row.split_at_mut(IMAGE_WIDTH);
                dst_left.write_copy_of_slice(left);
                dst_right.write_copy_of_slice(right);
            }
            Ok(())
        })
    }
}
