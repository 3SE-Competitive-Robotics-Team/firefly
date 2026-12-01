//! FC 遥测入口：工作线程按 `FI` 采样率排空 IMU 与飞控姿态，并共享一份快照。
use firefly_error::{Error, ErrorKind, Result};
use firefly_imu::{Estimator, Sample as ImuSample};
use firefly_pubsub::{
    attitude::{FC_ATTITUDE_BUFFER_SIZE, FC_ATTITUDE_TOPIC, FcAttitudeMessage},
    event::{TopicListener, wait_and_process},
    imu::{IMU_SUBSCRIPTION, IMU_TOPIC, ImuMessage},
    node::create_node,
    subscriber::Subscriber,
};
use iceoryx2::prelude::{CallbackProgression, ipc};
use iceoryx2::waitset::WaitSetBuilder;
use nalgebra::Vector3;
use std::sync::{
    Arc, Mutex,
    atomic::{AtomicBool, Ordering},
};
use std::thread::{self, JoinHandle};
use std::time::{Duration, Instant};

use super::{IMU_STALE_LIMIT, fc_attitude::FcAttitude};

#[derive(Clone, Copy)]
pub struct Sample {
    pub received: Instant,
    /// 地面静止窗口标定并去偏后的机体系角速率。
    pub rate: Vector3<f32>,
    pub specific_force: f64,
    /// 标定完成；未完成时角速率不可用于控制。
    pub ready: bool,
}

#[derive(Clone, Copy, Default)]
pub struct Snapshot {
    pub imu: Option<Sample>,
    pub attitude: FcAttitude,
    pub timestamp: f64,
    pub count: u64,
    /// Integrated acceleration in the FC local level frame (m/s).
    pub impulse: Vector3<f64>,
    pub motion_epoch: u64,
}

impl Snapshot {
    fn observe_imu(&mut self, msg: &ImuMessage, now: Instant, rate: Vector3<f32>, ready: bool) {
        let accel = Vector3::new(
            msg.linear_acceleration_x,
            msg.linear_acceleration_y,
            msg.linear_acceleration_z,
        );
        let specific_force = accel.norm();
        if !msg.timestamp.is_finite()
            || msg.timestamp < 0.
            || !rate.iter().all(|v| v.is_finite())
            || !specific_force.is_finite()
        {
            self.invalidate_imu();
            return;
        }
        let dt = msg.timestamp - self.timestamp;
        if self.count > 0 && dt <= 0. {
            return;
        }
        if self.imu.is_some() {
            if let Some(attitude) = self.attitude.fresh(msg.timestamp)
                && self.attitude.session_ok()
                && dt <= IMU_STALE_LIMIT.as_secs_f64()
            {
                let acceleration = attitude.rotation.cast::<f64>() * accel
                    - Vector3::z() * f64::from(firefly_flight::G);
                self.impulse += acceleration * dt;
            } else {
                self.invalidate_motion();
            }
        }
        self.imu = Some(Sample {
            received: now,
            rate,
            specific_force,
            ready,
        });
        self.timestamp = msg.timestamp;
        self.count += 1;
    }

    fn invalidate_imu(&mut self) {
        self.imu = None;
        self.invalidate_motion();
    }

    fn invalidate_motion(&mut self) {
        self.motion_epoch = self.motion_epoch.wrapping_add(1);
        self.impulse = Vector3::zeros();
    }
}

pub struct Worker {
    latest: Arc<Mutex<Snapshot>>,
    /// 地面静止窗口的标定许可；由控制线程按 `DISARMED` 更新。
    pub grounded: Arc<AtomicBool>,
    stop: Arc<AtomicBool>,
    handle: Option<JoinHandle<Result<()>>>,
}

impl Worker {
    pub fn spawn(options: firefly_imu::Options) -> Result<Self> {
        options.validate()?;
        let latest = Arc::new(Mutex::new(Snapshot::default()));
        let grounded = Arc::new(AtomicBool::new(true));
        let stop = Arc::new(AtomicBool::new(false));
        let (output, on_ground, stopping) = (latest.clone(), grounded.clone(), stop.clone());
        let handle = thread::Builder::new()
            .name("fc-imu".into())
            .spawn(move || {
                let _exit = std::mem::DropGuard::new((), |()| {
                    super::RUNNING.store(false, Ordering::Relaxed);
                });
                run(&output, &on_ground, &stopping, options)
            })
            .map_err(|e| Error::from(e).with_operation("spawn FC IMU worker"))?;
        Ok(Self {
            latest,
            grounded,
            stop,
            handle: Some(handle),
        })
    }

    pub fn snapshot(&self) -> Option<Snapshot> {
        self.latest.try_lock().ok().map(|snapshot| *snapshot)
    }

    pub fn finish(&mut self) -> Result<()> {
        self.stop.store(true, Ordering::Relaxed);
        if let Some(handle) = self.handle.take() {
            handle
                .join()
                .map_err(|_| Error::new(ErrorKind::Internal, "IMU 工作线程 panic"))??;
        }
        Ok(())
    }
}

impl Drop for Worker {
    fn drop(&mut self) {
        if let Err(error) = self.finish() {
            log::error!("IMU 工作线程退出: {error}");
        }
    }
}

fn run(
    output: &Mutex<Snapshot>,
    grounded: &AtomicBool,
    stop: &AtomicBool,
    options: firefly_imu::Options,
) -> Result<()> {
    let node = create_node().map_err(|e| e.with_operation("FC IMU node"))?;
    let imu = Subscriber::<ImuMessage>::with_options(&node, IMU_TOPIC, IMU_SUBSCRIPTION)?;
    let attitude = Subscriber::<FcAttitudeMessage>::with_options(
        &node,
        FC_ATTITUDE_TOPIC,
        firefly_pubsub::subscriber::SubscriberOptions {
            buffer_size: FC_ATTITUDE_BUFFER_SIZE,
            service_max_buffer_size: Some(FC_ATTITUDE_BUFFER_SIZE),
            max_publishers: Some(1),
        },
    )?;
    let imu_events = TopicListener::with_topic(&node, IMU_TOPIC)?;
    let waitset = WaitSetBuilder::new()
        .create::<ipc::Service>()
        .map_err(|e| Error::caused_by(ErrorKind::Internal, "create FC IMU WaitSet", e))?;
    let _imu_guard = waitset
        .attach_notification(&imu_events)
        .map_err(|e| Error::caused_by(ErrorKind::Internal, "attach FC IMU event", e))?;
    let _timeout_guard = waitset
        .attach_interval(Duration::from_millis(2))
        .map_err(|e| Error::caused_by(ErrorKind::Internal, "attach FC IMU timeout", e))?;

    let mut estimator = Estimator::new(options)?;
    let mut snapshot = Snapshot::default();
    let mut rejected = false;
    let mut last_log = Instant::now();
    wait_and_process(&waitset, "FC IMU waitset", |_| {
        if stop.load(Ordering::Relaxed) || !super::RUNNING.load(Ordering::Relaxed) {
            return Ok(CallbackProgression::Stop);
        }
        match imu_events.drain() {
            Ok(_) => {}
            Err(e) if e.kind() == ErrorKind::Interrupted => {
                return Ok(CallbackProgression::Continue);
            }
            Err(e) => return Err(e),
        }
        let now = Instant::now();
        let mut changed = false;
        while let Some(msg) = attitude.receive()? {
            snapshot.attitude.observe(*msg, now);
            changed = true;
        }
        while let Some(msg) = imu.receive()? {
            let sample = ImuSample {
                timestamp: msg.timestamp,
                gyro: Vector3::new(
                    msg.angular_velocity_x,
                    msg.angular_velocity_y,
                    msg.angular_velocity_z,
                ),
                accel: Vector3::new(
                    msg.linear_acceleration_x,
                    msg.linear_acceleration_y,
                    msg.linear_acceleration_z,
                ),
            };
            match estimator.observe(sample, grounded.load(Ordering::Relaxed)) {
                Ok(true) => {
                    snapshot.observe_imu(
                        &msg,
                        now,
                        estimator.rate().cast::<f32>(),
                        estimator.state().is_some(),
                    );
                    rejected = false;
                }
                Ok(false) => {}
                Err(error) => {
                    if !rejected {
                        log::warn!("IMU 样本拒绝: {error}");
                    }
                    rejected = true;
                    snapshot.invalidate_imu();
                }
            }
            changed = true;
        }
        if changed && let Ok(mut latest) = output.lock() {
            *latest = snapshot;
        }
        if last_log.elapsed() >= Duration::from_secs(1) {
            log::debug!("FC IMU worker 已收 {} 条", snapshot.count);
            last_log = now;
        }
        Ok(CallbackProgression::Continue)
    })
}
