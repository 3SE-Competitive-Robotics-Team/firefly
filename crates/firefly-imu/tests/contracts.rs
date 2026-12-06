//! 独立解析、有限差分与最终输出契约；时间单位秒，角度单位 rad。
#![allow(clippy::float_cmp)]
use firefly_imu::{
    AttitudeState, Estimator, Matrix6, Options, Sample, gravity_jacobian, right_jacobian,
    transition,
};
use nalgebra::{Matrix3, SVector, UnitQuaternion, Vector3};
fn state() -> AttitudeState {
    AttitudeState {
        rotation: UnitQuaternion::identity(),
        bias: Vector3::zeros(),
        covariance: Matrix6::identity() * 0.001,
    }
}

fn accel_options() -> Options {
    Options {
        gravity: 9.8,
        accel_model_std: 0.08,
        accel_density: 0.001,
        accel_nis_limit: 8.,
        ..Options::default()
    }
}

fn stationary_options() -> Options {
    Options {
        stationary_seconds: 2.,
        max_dt: 0.05,
        stationary_gyro_std: 0.003,
        stationary_accel_std: 0.07,
        stationary_gyro_max: 0.06,
        stationary_accel_error: 0.2,
        gyro_density: 1.5e-4,
        ..accel_options()
    }
}

fn sample(t: f64, options: Options) -> Sample {
    Sample {
        timestamp: t,
        gyro: Vector3::zeros(),
        accel: Vector3::z() * options.gravity,
    }
}
fn initialized(options: Options) -> Estimator {
    let mut e = Estimator::new(options).unwrap();
    for i in 0..=210 {
        e.observe(sample(f64::from(i) * 0.01, options), true)
            .unwrap();
    }
    assert!(e.state().is_some());
    e
}

fn perturb(s: &AttitudeState, delta: SVector<f64, 6>) -> AttitudeState {
    AttitudeState {
        rotation: s.rotation
            * UnitQuaternion::from_scaled_axis(delta.fixed_rows::<3>(0).into_owned()),
        bias: s.bias + delta.fixed_rows::<3>(3),
        covariance: s.covariance,
    }
}
fn error(a: &AttitudeState, b: &AttitudeState) -> SVector<f64, 6> {
    let mut e = SVector::<f64, 6>::zeros();
    e.fixed_rows_mut::<3>(0)
        .copy_from(&(a.rotation.inverse() * b.rotation).scaled_axis());
    e.fixed_rows_mut::<3>(3).copy_from(&(b.bias - a.bias));
    e
}
#[test]
fn zero_time_identity_and_zero_rate_noise_have_closed_form() {
    let mut s = state();
    let original = s.clone();
    let o = Options::default();
    s.predict(Vector3::z(), 0., &o).unwrap();
    assert_eq!(s.covariance, original.covariance);
    assert_eq!(s.rotation, original.rotation);
    let dt = 0.01;
    s.predict(Vector3::zeros(), dt, &o).unwrap();
    for i in 0..3 {
        let angular = 0.001
            + 0.001 * dt * dt
            + o.gyro_density.powi(2) * dt
            + o.bias_walk.powi(2) * dt.powi(3) / 3.;
        let cross = -0.001 * dt - o.bias_walk.powi(2) * dt * dt / 2.;
        assert!((s.covariance[(i, i)] - angular).abs() < 1e-14);
        assert!((s.covariance[(i, i + 3)] - cross).abs() < 1e-14);
        assert!((s.covariance[(i + 3, i + 3)] - (0.001 + o.bias_walk.powi(2) * dt)).abs() < 1e-14);
    }
}

#[test]
fn one_second_process_covariance_is_independent_of_sample_rate() {
    let o = Options::default();
    for hz in [100, 1000] {
        let mut s = state();
        for _ in 0..hz {
            s.predict(Vector3::zeros(), 1. / f64::from(hz), &o).unwrap();
        }
        // T=1s 的闭式积分，含零偏随机游走对姿态的贡献和交叉协方差。
        for i in 0..3 {
            let angular = 0.002 + o.gyro_density.powi(2) + o.bias_walk.powi(2) / 3.;
            let cross = -0.001 - o.bias_walk.powi(2) / 2.;
            let bias = 0.001 + o.bias_walk.powi(2);
            assert!((s.covariance[(i, i)] - angular).abs() < 1e-14);
            assert!((s.covariance[(i, i + 3)] - cross).abs() < 1e-14);
            assert!((s.covariance[(i + 3, i + 3)] - bias).abs() < 1e-14);
        }
    }
}
#[test]
fn transition_matches_independent_nominal_dynamics_difference() {
    let o = Options::default();
    let gyro = Vector3::new(0.3, -0.5, 0.8);
    let dt = 0.02;
    let mut before = state();
    before.rotation = UnitQuaternion::from_euler_angles(0.4, -0.2, 0.6);
    before.bias = Vector3::new(0.01, -0.02, 0.03);
    let mut nominal = before.clone();
    nominal.predict(gyro, dt, &o).unwrap();
    let expected = transition(gyro - before.bias, dt);
    let eps = 1e-6;
    for axis in 0..6 {
        let mut d = SVector::<f64, 6>::zeros();
        d[axis] = eps;
        let mut plus = perturb(&before, d);
        let mut minus = perturb(&before, -d);
        plus.rotation *= UnitQuaternion::from_scaled_axis((gyro - plus.bias) * dt);
        minus.rotation *= UnitQuaternion::from_scaled_axis((gyro - minus.bias) * dt);
        let fd = (error(&nominal, &plus) - error(&nominal, &minus)) / (2. * eps);
        assert!((fd - expected.column(axis)).amax() < 1e-9);
    }
}
#[test]
fn gravity_and_injection_reset_jacobians_match_central_differences() {
    let rotation = UnitQuaternion::from_euler_angles(0.2, -0.3, 0.7);
    let predicted = rotation.inverse() * Vector3::z() * 9.81;
    let h = gravity_jacobian(predicted);
    let delta = Vector3::new(0.1, -0.2, 0.15);
    let eps = 1e-6;
    for i in 0..3 {
        let d = Vector3::ith(i, eps);
        let hp = (rotation * UnitQuaternion::from_scaled_axis(d)).inverse() * Vector3::z() * 9.81;
        let hm = (rotation * UnitQuaternion::from_scaled_axis(-d)).inverse() * Vector3::z() * 9.81;
        assert!(((hp - hm) / (2. * eps) - h.column(i)).amax() < 1e-8);
        let reset = UnitQuaternion::from_scaled_axis(-delta);
        let rp = (reset * UnitQuaternion::from_scaled_axis(delta + d)).scaled_axis();
        let rm = (reset * UnitQuaternion::from_scaled_axis(delta - d)).scaled_axis();
        assert!(((rp - rm) / (2. * eps) - right_jacobian(delta).column(i)).amax() < 1e-9);
    }
}
#[test]
fn zero_innovation_still_reduces_tilt_covariance_without_observing_yaw() {
    let mut s = state();
    let p = s.covariance;
    let o = Options::default();
    let gate = s
        .correct_accel(Vector3::z() * o.gravity, 0.01, true, &o)
        .unwrap();
    assert!(gate.accepted);
    assert_eq!(s.rotation, UnitQuaternion::identity());
    assert!(s.covariance[(0, 0)] < p[(0, 0)]);
    assert_eq!(s.covariance[(2, 2)], p[(2, 2)]);
    let r = o.accel_density.powi(2) / 0.01 + o.accel_model_std.powi(2);
    let analytic = 1. / (1. / p[(0, 0)] + o.gravity.powi(2) / r);
    assert!((s.covariance[(0, 0)] - analytic).abs() < 1e-14);
}
#[test]
fn tilted_estimate_corrects_toward_gravity_and_dynamic_acceleration_cannot_level_it() {
    let o = accel_options();
    let mut s = state();
    s.rotation = UnitQuaternion::from_scaled_axis(Vector3::y() * 0.02);
    assert!(
        s.correct_accel(Vector3::z() * o.gravity, 0.01, true, &o)
            .unwrap()
            .accepted
    );
    assert!(s.rotation.angle() < 0.002);
    s.rotation = UnitQuaternion::from_scaled_axis(Vector3::y() * 0.35);
    let before = s.clone();
    let acceleration = Vector3::z() * (o.gravity / 0.35_f64.cos());
    assert!(
        !s.correct_accel(acceleration, 0.01, false, &o)
            .unwrap()
            .accepted
    );
    assert_eq!(s.rotation, before.rotation);
    assert_eq!(s.covariance, before.covariance);
}
#[test]
fn nis_matches_scalar_analytic_value_and_rejects_outliers_without_forced_recovery() {
    let o = accel_options();
    let mut s = state();
    let original = s.clone();
    let a = Vector3::new(1., 0., o.gravity);
    let expected = 1.
        / (o.gravity.powi(2) * 0.001 + o.accel_density.powi(2) / 0.01 + o.accel_model_std.powi(2));
    assert!((s.correct_accel(a, 0.01, false, &o).unwrap().nis - expected).abs() < 1e-12);
    for _ in 0..100 {
        let gate = s
            .correct_accel(Vector3::new(5., 0., o.gravity), 0.01, true, &o)
            .unwrap();
        assert!(gate.nis > o.accel_nis_limit);
        assert!(!gate.accepted);
    }
    assert_eq!(s.covariance, original.covariance);
    // 巨大 P 可以让错误方向通过 NIS；空中禁用条件仍必须拒绝。
    s.covariance = Matrix6::identity() * 100.;
    let gate = s
        .correct_accel(Vector3::new(1., 0., o.gravity), 0.01, false, &o)
        .unwrap();
    assert!(gate.nis < o.accel_nis_limit);
    assert!(!gate.accepted);
}

#[test]
fn stationary_initialization_estimates_tilt_bias_and_rejects_motion() {
    let o = stationary_options();
    let mut e = Estimator::new(o).unwrap();
    for i in 0..300 {
        let mut s = sample(f64::from(i) * 0.01, o);
        s.accel.x = if i % 2 == 0 { 1. } else { -1. };
        e.observe(s, true).unwrap();
    }
    assert!(e.state().is_none());
    let rotation = UnitQuaternion::from_euler_angles(0.2, -0.1, 0.);
    let bias = Vector3::new(0.01, -0.02, 0.005);
    for i in 300..550 {
        let mut s = sample(f64::from(i) * 0.01, o);
        s.gyro = bias;
        s.accel = rotation.inverse() * Vector3::z() * o.gravity;
        e.observe(s, true).unwrap();
    }
    let state = e.state().unwrap();
    assert!((state.bias - bias).norm() < 1e-12);
    assert!(
        (state.rotation.inverse() * Vector3::z() - rotation.inverse() * Vector3::z()).norm()
            < 1e-10
    );
}
#[test]
fn constant_gyro_follows_analytic_rotation_at_multiple_sample_rates() {
    for hz in [100., 1000.] {
        let mut s = state();
        s.bias = Vector3::new(0.01, -0.02, 0.005);
        let o = Options::default();
        let omega = Vector3::new(0.2, -0.3, 0.4);
        for _ in 0..hz as usize {
            s.predict(omega + s.bias, 1. / hz, &o).unwrap();
        }
        assert!((s.rotation.inverse() * UnitQuaternion::from_scaled_axis(omega)).angle() < 1e-12);
        s.validate().unwrap();
    }
}
#[test]
fn timestamps_and_gaps_cannot_silently_reset_estimator() {
    let o = stationary_options();
    let mut e = initialized(o);
    let before = e.state().unwrap().clone();
    assert!(!e.observe(sample(2.1, o), true).unwrap());
    assert!(!e.observe(sample(1., o), true).unwrap());
    assert_eq!(e.state().unwrap().covariance, before.covariance);
    assert!(e.observe(sample(3., o), false).is_err());
    assert!(e.state().is_none());
}

#[test]
fn invalid_configuration_measurements_and_covariances_are_rejected() {
    assert!(
        Estimator::new(Options {
            gyro_density: f64::NAN,
            ..Options::default()
        })
        .is_err()
    );
    let o = stationary_options();
    let mut e = initialized(o);
    let mut bad = sample(2.11, o);
    bad.gyro.x = f64::NAN;
    assert!(e.observe(bad, false).is_err());
    let mut s = state();
    s.covariance[(0, 0)] = -1.;
    assert!(s.validate().is_err());
    s = state();
    s.covariance[(0, 1)] = 0.1;
    assert!(s.validate().is_err());
    let h = gravity_jacobian(Vector3::z() * 9.81);
    assert_eq!(h.fixed_view::<3, 3>(0, 3), Matrix3::zeros());
}

#[test]
fn initialization_bias_covariance_follows_density_rate_and_window() {
    for (density, hz, seconds) in [
        (2e-4, 100, 2.),
        (2e-4, 1000, 2.),
        (0.004, 100, 2.),
        (0.004, 50, 4.),
    ] {
        let options = Options {
            gyro_density: density,
            stationary_seconds: seconds,
            ..stationary_options()
        };
        let mut e = Estimator::new(options).unwrap();
        let count = (seconds * f64::from(hz)) as usize;
        for i in 0..=count {
            let mut s = sample(i as f64 / f64::from(hz), options);
            s.gyro = Vector3::new(0.001, -0.002, 0.003);
            e.observe(s, true).unwrap();
        }
        let n = (count + 1) as f64;
        let dt = 1. / f64::from(hz);
        let expected = density.powi(2) / (dt * n)
            + options.bias_walk.powi(2) * dt * (n - 1.) * n * (2. * n - 1.) / (6. * n * n);
        let s = e.state().unwrap();
        assert!((s.bias - Vector3::new(0.001, -0.002, 0.003)).norm() < 1e-14);
        assert!(
            (s.covariance.fixed_view::<3, 3>(3, 3) - Matrix3::identity() * expected).amax() < 1e-17
        );
        assert!(s.covariance.cholesky().is_some());
    }
}

#[test]
fn stationary_detection_accounts_for_sample_noise_without_accepting_motion() {
    for hz in [100, 1000] {
        for moving in [false, true] {
            let options = stationary_options();
            let mut e = Estimator::new(options).unwrap();
            let gyro_std = if moving {
                0.02
            } else {
                options.gyro_density * f64::from(hz).sqrt()
            };
            let accel_std = options.accel_density * f64::from(hz).sqrt();
            let intervals = (options.stationary_seconds * f64::from(hz)).round() as u32;
            for i in 0..=intervals {
                let sign = if i % 2 == 0 { 1. } else { -1. };
                let mut s = sample(f64::from(i) / f64::from(hz), options);
                s.gyro = Vector3::repeat(sign * gyro_std);
                s.accel += Vector3::repeat(sign * accel_std);
                e.observe(s, true).unwrap();
                if i < intervals {
                    assert!(e.state().is_none());
                }
            }
            assert_eq!(e.state().is_some(), !moving, "hz={hz}, moving={moving}");
        }
    }
}

#[test]
fn stationary_noise_preserves_the_chosen_yaw_gauge() {
    for mut seed in [0x1234_5678_u32, 0x0064_5019, 0x0a59_cb75, 13] {
        let options = stationary_options();
        let mut estimator = Estimator::new(options).unwrap();
        let mut noise = || {
            seed ^= seed << 13;
            seed ^= seed >> 17;
            seed ^= seed << 5;
            (f64::from(seed) / f64::from(u32::MAX) * 2. - 1.) * 3_f64.sqrt()
        };
        for i in 0..=4000 {
            let mut measured = sample(f64::from(i) * 0.001, options);
            measured.gyro =
                Vector3::from_fn(|_, _| noise()) * (options.gyro_density / 0.001_f64.sqrt());
            measured.accel +=
                Vector3::from_fn(|_, _| noise()) * (options.accel_density / 0.001_f64.sqrt());
            estimator.observe(measured, true).unwrap();
            if let Some(estimate) = estimator.state() {
                assert!(
                    estimate.rotation.euler_angles().2.abs() < 0.01,
                    "static gravity cannot determine or rotate the chosen heading at t={}",
                    measured.timestamp
                );
                assert!((estimate.rotation * Vector3::z() - Vector3::z()).norm() < 0.01);
            }
        }
        assert!(estimator.state().is_some());
    }
}

#[test]
fn stationary_covariance_handles_irregular_samples_cross_terms_and_invalid_data() {
    use firefly_imu::gyro_mean_covariance;
    let samples = [
        (0., Vector3::new(1., 2., 0.)),
        (0.1, Vector3::new(-1., -2., 0.)),
        (0.3, Vector3::zeros()),
    ];
    let c = gyro_mean_covariance(samples.into_iter(), 0.01, 0.02).unwrap();
    let white = 0.01_f64.powi(2) * (10. + 10. + 5.) / 9.;
    let walk = 0.02_f64.powi(2) * (0.1 + 4. * 0.2) / 9.;
    let scatter = Matrix3::new(2., 4., 0., 4., 8., 0., 0., 0., 0.) / 6.;
    assert!((c - scatter - Matrix3::identity() * (white + walk)).amax() < 1e-15);
    for times in [[0., 0., 1.], [0., -1., 1.], [0., f64::NAN, 1.]] {
        assert!(
            gyro_mean_covariance(times.into_iter().map(|t| (t, Vector3::zeros())), 0.01, 0.02)
                .is_none()
        );
    }
    assert!(gyro_mean_covariance(samples[..1].iter().copied(), 0.01, 0.02).is_none());
    assert!(gyro_mean_covariance(samples.into_iter(), f64::NAN, 0.02).is_none());
}
