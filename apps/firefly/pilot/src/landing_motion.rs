use super::{IMU_STALE_LIMIT, Inputs};
use firefly_flight::LandingHorizontalMotion;
use nalgebra::{UnitQuaternion, Vector3};

/// Use direct odometry when at least six established landmarks have binocular support.
const MIN_STEREO_LANDMARKS: u32 = 6;
const MAX_VISUAL_AGE_S: f64 = 0.15;
const MAX_INERTIAL_INTERVAL_S: f64 = 5.;

struct Anchor {
    visual_time: f64,
    imu_time: f64,
    velocity: Vector3<f32>,
    odom_from_fc: UnitQuaternion<f32>,
    impulse: Vector3<f64>,
    acceleration_error: Vector3<f64>,
    vertical: VerticalEstimate,
    support_observed: bool,
}

#[derive(Clone, Copy)]
pub(super) struct VerticalEstimate {
    pub time: f64,
    pub z: f32,
    pub vz: f32,
}

#[derive(Default)]
pub(super) struct Observer {
    anchor: Option<Anchor>,
    calibration: Calibration,
    motion_epoch: u64,
}

#[derive(Default)]
struct Calibration {
    start: Option<MotionSample>,
    fit: Option<(f64, Vector3<f64>)>,
}

#[derive(Clone, Copy)]
struct MotionSample {
    time: f64,
    impulse: Vector3<f64>,
    velocity: Vector3<f32>,
}

impl Calibration {
    // The difference of two velocity changes isolates acceleration error, including
    // gravity leakage from FC tilt. Actual approach braking is present in both.
    fn observe(
        &mut self,
        now: MotionSample,
        fc_from_odom: UnitQuaternion<f32>,
    ) -> Option<Vector3<f64>> {
        let start = *self.start.get_or_insert(now);
        let dt = now.time - start.time;
        if dt >= 1. {
            let measured = fc_from_odom * (now.velocity - start.velocity);
            let error = (now.impulse - start.impulse - measured.cast::<f64>()) / dt;
            self.fit = (dt <= 1.15 && error.norm() <= 0.15).then_some((now.time, error));
            self.start = Some(now);
        }
        self.fit
            .filter(|(t, _)| now.time - t <= 1.15)
            .map(|(_, e)| e)
    }
}

impl Observer {
    /// A supported landing supplies one zero-velocity measurement at the pad plane.
    /// Subsequent IMU impulses remain observable during the disarm confirmation.
    pub(super) fn observe_support(&mut self, ground_z: f32) {
        if let Some(anchor) = &mut self.anchor
            && !anchor.support_observed
        {
            anchor.velocity.z -= anchor.vertical.vz;
            anchor.vertical.vz = 0.;
            anchor.vertical.z = ground_z;
            anchor.support_observed = true;
        }
    }

    pub(super) fn vertical(&self) -> Option<VerticalEstimate> {
        self.anchor.as_ref().map(|a| a.vertical)
    }

    pub(super) fn observe(
        &mut self,
        inputs: &Inputs,
        landing_height: Option<f32>,
    ) -> LandingHorizontalMotion {
        use LandingHorizontalMotion::{InertialSpeed, Odometry, Unavailable};
        let sensors = inputs.sensors;
        let imu_time = inputs.imu_time();
        if self.motion_epoch != sensors.motion_epoch {
            *self = Self {
                motion_epoch: sensors.motion_epoch,
                ..Self::default()
            };
        }
        let (Some(imu), Some(odom), Some(vio), Some(odom_from_fc)) = (
            sensors.imu,
            inputs.estimate,
            inputs.vio.fresh(imu_time),
            inputs.level_from_fc,
        ) else {
            *self = Self::default();
            return Unavailable;
        };
        if landing_height.is_none()
            || sensors.attitude.fresh(imu_time).is_none()
            || !sensors.attitude.session_ok()
            || !imu.ready
            || imu.received.elapsed() > IMU_STALE_LIMIT
            || !odom.initialized
            || odom.received_at.elapsed() > IMU_STALE_LIMIT
            || (odom.timestamp - imu_time).abs() > IMU_STALE_LIMIT.as_secs_f64()
            || (odom.timestamp - vio.timestamp).abs() > IMU_STALE_LIMIT.as_secs_f64()
        {
            *self = Self::default();
            return Unavailable;
        }
        if vio.stereo_landmarks >= MIN_STEREO_LANDMARKS
            && (imu_time - vio.posterior_time).abs() <= MAX_VISUAL_AGE_S
        {
            let error = self.calibration.observe(
                MotionSample {
                    time: imu_time,
                    impulse: sensors.impulse,
                    velocity: odom.velocity,
                },
                odom_from_fc.inverse(),
            );
            self.anchor = error
                .filter(|_| landing_height.is_some_and(|h| h.abs() <= 0.3))
                .map(|acceleration_error| Anchor {
                    support_observed: false,
                    visual_time: vio.posterior_time,
                    imu_time,
                    acceleration_error,
                    velocity: odom.velocity,
                    odom_from_fc,
                    impulse: sensors.impulse,
                    vertical: VerticalEstimate {
                        time: imu_time,
                        z: odom.position.z,
                        vz: odom.velocity.z,
                    },
                });
            return Odometry;
        }
        let Some(anchor) = &mut self.anchor else {
            return Unavailable;
        };
        if !(0.0..=MAX_INERTIAL_INTERVAL_S).contains(&(imu_time - anchor.visual_time)) {
            return Unavailable;
        }
        let dv = sensors.impulse
            - anchor.impulse
            - anchor.acceleration_error * (imu_time - anchor.imu_time);
        let velocity = anchor.velocity + anchor.odom_from_fc * dv.cast::<f32>();
        let vz = velocity.z;
        let dt = (imu_time - anchor.vertical.time) as f32;
        anchor.vertical.z += anchor.vertical.vz.midpoint(vz) * dt;
        anchor.vertical.time = imu_time;
        anchor.vertical.vz = vz;
        InertialSpeed(velocity.xy().norm())
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn support_corrects_the_vertical_anchor_once_and_preserves_subsequent_motion() {
        let mut observer = Observer {
            anchor: Some(Anchor {
                visual_time: 4.,
                imu_time: 4.,
                velocity: Vector3::new(0.02, 0., -0.12),
                odom_from_fc: UnitQuaternion::identity(),
                impulse: Vector3::zeros(),
                acceleration_error: Vector3::zeros(),
                vertical: VerticalEstimate {
                    time: 4.8,
                    z: 1.04,
                    vz: 0.03,
                },
                support_observed: false,
            }),
            ..Default::default()
        };
        observer.observe_support(1.);
        let anchor = observer.anchor.as_mut().unwrap();
        assert_eq!(anchor.vertical.z, 1.);
        assert_eq!(anchor.vertical.vz, 0.);
        assert!((anchor.velocity.z + 0.15).abs() < 1e-6);
        assert_eq!(anchor.velocity.x, 0.02);
        anchor.vertical.z = 1.07;
        anchor.vertical.vz = 0.2;
        observer.observe_support(1.);
        assert_eq!(observer.vertical().unwrap().vz, 0.2);
        assert_eq!(observer.vertical().unwrap().z, 1.07);
    }

    #[test]
    fn calibration_preserves_real_acceleration_in_a_different_heading_frame() {
        let mut calibration = Calibration::default();
        let rotation =
            UnitQuaternion::from_axis_angle(&Vector3::z_axis(), std::f32::consts::FRAC_PI_2);
        let mut sample = MotionSample {
            time: 0.,
            impulse: Vector3::zeros(),
            velocity: Vector3::zeros(),
        };
        assert!(calibration.observe(sample, rotation).is_none());
        sample.time = 1.;
        sample.velocity.x = 0.4;
        sample.impulse = Vector3::new(0.04, 0.4, 0.);
        let error = calibration.observe(sample, rotation).unwrap();
        assert!((error - Vector3::new(0.04, 0., 0.)).norm() < 1e-6);
        sample.time = 2.;
        sample.impulse.y += 0.3;
        assert!(calibration.observe(sample, rotation).is_none());
    }
}
