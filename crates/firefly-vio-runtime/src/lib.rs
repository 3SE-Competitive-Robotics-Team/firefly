mod publish;
pub use publish::{Publishers, Sample, publish_pose_diagnostic, publish_scalar_diagnostic};

use firefly_error::{Error, ErrorKind, Result};
use firefly_imu_propagation::ImuSample;
use firefly_pubsub::{
    event::{TopicListener, wait_and_process},
    imu::{IMU_SUBSCRIPTION, IMU_TOPIC, ImuMessage},
    node::create_node,
    subscriber::Subscriber,
};
use iceoryx2::prelude::{CallbackProgression, ipc};
use iceoryx2::waitset::{WaitSetAttachmentError, WaitSetBuilder, WaitSetCreateError};
use jiff::Timestamp;
use nalgebra::Vector3;
use std::{
    mem::DropGuard,
    sync::{
        Arc,
        atomic::{AtomicBool, AtomicI64, Ordering},
    },
    time::Duration,
};

#[derive(Clone)]
pub struct Topics {
    pub imu: String,
    pub odometry: String,
    pub corrected: String,
    pub navigation: String,
    pub attitude: String,
}
impl Default for Topics {
    fn default() -> Self {
        Self {
            imu: IMU_TOPIC.into(),
            odometry: firefly_pubsub::odom::ODOM_TOPIC.into(),
            corrected: firefly_pubsub::odom::CORRECTED_ODOM_TOPIC.into(),
            navigation: firefly_pubsub::navigation::NAVIGATION_TOPIC.into(),
            attitude: firefly_pubsub::attitude::ATTITUDE_TOPIC.into(),
        }
    }
}

pub struct Options {
    pub process: &'static str,
    pub topics: Topics,
    pub diagnostics: bool,
    pub external_localization: bool,
    pub imu_latency_entity: &'static str,
}

/// Latest measurement admitted by the estimator adapter. Images must not pass this watermark.
#[derive(Clone)]
pub struct ImuWatermark(Arc<AtomicI64>);
impl Default for ImuWatermark {
    fn default() -> Self {
        Self(Arc::new(AtomicI64::new(i64::MIN)))
    }
}
impl ImuWatermark {
    pub fn store(&self, time: Timestamp) {
        if let Ok(ns) = i64::try_from(time.as_nanosecond()) {
            self.0.store(ns, Ordering::Release);
        }
    }
    #[must_use]
    pub fn load(&self) -> Option<Timestamp> {
        let ns = self.0.load(Ordering::Acquire);
        (ns != i64::MIN)
            .then(|| Timestamp::from_nanosecond(i128::from(ns)).ok())
            .flatten()
    }
}

/// Algorithm-specific queue, posterior and coordinate conversion only.
pub trait ImuAdapter {
    /// Drain committed posteriors before consuming the next batch of IMU samples.
    /// # Errors
    /// Returns estimator/publication failures.
    fn posteriors(&mut self, publishers: &Publishers) -> Result<()>;
    /// Admit an IMU measurement to the estimator before advancing its watermark.
    /// # Errors
    /// Returns a closed/full estimator ingress error.
    fn enqueue(&mut self, sample: ImuSample) -> Result<()>;
    /// Replay/advance the shared predictor and adapt its coordinates.
    /// # Errors
    /// Returns prediction or coordinate conversion failures.
    fn predict(&mut self, sample: ImuSample) -> Result<Option<Sample>>;
    /// Release adapter-owned outputs/workers even after a processing error.
    /// # Errors
    /// Returns worker shutdown failures.
    fn finish(self) -> Result<()>
    where
        Self: Sized,
    {
        Ok(())
    }
}

/// Run on a dedicated thread; all IPC endpoints are created and dropped on that thread.
/// # Errors
/// Returns IPC, adapter, input validation or shutdown failures.
pub fn run_imu<A: ImuAdapter>(
    options: &Options,
    watermark: &ImuWatermark,
    stop: &AtomicBool,
    build: impl FnOnce() -> Result<A>,
) -> Result<()> {
    let _stopping = DropGuard::new(stop, |stop| stop.store(true, Ordering::Release));
    let node = create_node()?;
    let log_ipc = firefly_observability::init_ipc(&node, options.process);
    let imu = Subscriber::<ImuMessage>::with_options(&node, &options.topics.imu, IMU_SUBSCRIPTION)?;
    let events = TopicListener::with_topic(&node, &options.topics.imu)?;
    let mut publishers = Publishers::open(&node, options)?;
    let waitset = WaitSetBuilder::new()
        .create::<ipc::Service>()
        .map_err(|e| {
            let kind = match e {
                WaitSetCreateError::InsufficientResources => ErrorKind::ResourceExhausted,
                WaitSetCreateError::InternalError => ErrorKind::Internal,
            };
            Error::caused_by(kind, "create IMU WaitSet", e).with_operation("vio.imu")
        })?;
    let _notification = waitset
        .attach_notification(&events)
        .map_err(|e| attachment_error("attach IMU event", e))?;
    let _timeout = waitset
        .attach_interval(Duration::from_millis(2))
        .map_err(|e| attachment_error("attach IMU timeout", e))?;
    let mut adapter = build()?;
    let mut last_time = None;
    let mut admitted = 0u64;
    let mut published = 0u64;
    let result = wait_and_process(&waitset, "vio.imu", |_| {
        if stop.load(Ordering::Acquire) {
            return Ok(CallbackProgression::Stop);
        }
        match events.drain() {
            Ok(_) => {}
            Err(e) if e.kind() == ErrorKind::Interrupted => {
                return Ok(CallbackProgression::Continue);
            }
            Err(e) => return Err(e),
        }
        firefly_observability::pump_log_ipc(&log_ipc);
        adapter.posteriors(&publishers)?;
        while let Some(packet) = imu.receive()? {
            let trace = *packet.user_header();
            let _span = trace.continue_span("vio-receive-imu");
            let (time, sample) = measurement(&packet)?;
            if last_time.is_some_and(|last| time <= last) {
                continue;
            }
            firefly_observability::set_sim_time(packet.timestamp);
            last_time = Some(time);
            adapter.enqueue(sample)?;
            admitted += 1;
            trace_accepted(admitted, packet.timestamp);
            if log::log_enabled!(target: "vio-input", log::Level::Debug)
                && let Some(viz) = publishers.viz()
            {
                publish_scalar_diagnostic(
                    viz,
                    packet.timestamp,
                    "vio/input/gyro_rad_s",
                    sample.gyro.into(),
                );
                publish_scalar_diagnostic(
                    viz,
                    packet.timestamp,
                    "vio/input/accel_m_s2",
                    sample.accel.into(),
                );
            }
            watermark.store(time);
            if let Some(output) = adapter.predict(sample)? {
                publishers.publish(&output, packet.timestamp)?;
                published += 1;
                if published.is_multiple_of(10) && trace.send_ts_secs > 0 {
                    let ms = (Timestamp::now().as_nanosecond()
                        - trace.send_timestamp().as_nanosecond())
                        as f64
                        * 1e-6;
                    publishers.ipc(packet.timestamp, ms.max(0.0))?;
                }
            }
        }
        Ok(CallbackProgression::Continue)
    });
    log::info!("IMU accepted={admitted} last={last_time:?}");
    firefly_observability::pump_log_ipc(&log_ipc);
    stop.store(true, Ordering::Release);
    let finished = adapter.finish();
    result.and(finished)
}

fn measurement(packet: &ImuMessage) -> Result<(Timestamp, ImuSample)> {
    let time = sensor_time(packet.timestamp)?;
    let sample = ImuSample {
        timestamp_ns: time.as_nanosecond(),
        gyro: Vector3::new(
            packet.angular_velocity_x,
            packet.angular_velocity_y,
            packet.angular_velocity_z,
        ),
        accel: Vector3::new(
            packet.linear_acceleration_x,
            packet.linear_acceleration_y,
            packet.linear_acceleration_z,
        ),
    };
    if sample
        .gyro
        .iter()
        .chain(sample.accel.iter())
        .any(|v| !v.is_finite())
    {
        return Err(
            Error::new(ErrorKind::InvalidData, "nonfinite IMU measurement")
                .with_operation("vio.imu"),
        );
    }
    Ok((time, sample))
}

/// # Errors
/// Rejects negative, nonfinite and unrepresentable measurement times.
pub fn sensor_time(seconds: f64) -> Result<Timestamp> {
    if !seconds.is_finite() || seconds < 0.0 {
        return Err(
            Error::new(ErrorKind::InvalidData, "invalid sensor timestamp")
                .with_operation("vio.imu"),
        );
    }
    Timestamp::from_nanosecond((seconds * 1e9).round() as i128).map_err(|e| {
        Error::caused_by(
            ErrorKind::OutOfRange,
            "sensor timestamp outside representable range",
            e,
        )
        .with_operation("vio.imu")
    })
}

fn attachment_error(message: &'static str, source: WaitSetAttachmentError) -> Error {
    let kind = match source {
        WaitSetAttachmentError::InsufficientCapacity
        | WaitSetAttachmentError::InsufficientResources => ErrorKind::ResourceExhausted,
        WaitSetAttachmentError::AlreadyAttached | WaitSetAttachmentError::InternalError => {
            ErrorKind::Internal
        }
    };
    Error::caused_by(kind, message, source).with_operation("vio.imu")
}

fn trace_accepted(admitted: u64, stamp: f64) {
    if admitted.is_multiple_of(8192) {
        log::debug!(target: "vio-receive", "IMU accepted={admitted} stamp={stamp:.6}");
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::error::Error as _;

    #[test]
    fn waitset_attachment_preserves_resource_failure_and_source() {
        let source = WaitSetAttachmentError::InsufficientCapacity;
        let error = attachment_error("attach IMU event", source);
        assert_eq!(error.kind(), ErrorKind::ResourceExhausted);
        assert_eq!(
            error
                .source()
                .unwrap()
                .downcast_ref::<WaitSetAttachmentError>(),
            Some(&source)
        );
    }

    #[test]
    fn measurement_classifies_invalid_values_and_timestamp_overflow() {
        for stamp in [-1.0, f64::NAN, f64::INFINITY] {
            assert_eq!(
                sensor_time(stamp).unwrap_err().kind(),
                ErrorKind::InvalidData
            );
        }
        let packet = ImuMessage {
            timestamp: 1.,
            angular_velocity_x: f64::NAN,
            ..ImuMessage::default()
        };
        assert_eq!(
            measurement(&packet).unwrap_err().kind(),
            ErrorKind::InvalidData
        );
        let overflow = sensor_time(f64::MAX).unwrap_err();
        assert_eq!(overflow.kind(), ErrorKind::OutOfRange);
        assert!(overflow.source().unwrap().is::<jiff::Error>());
    }
}
