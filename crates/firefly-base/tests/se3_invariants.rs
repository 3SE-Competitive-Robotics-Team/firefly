//! Property-level invariants of the SE(3) primitives used by VIO, mapping and planning.
//!
//! Example tests pin individual inputs; these properties cover the whole domain the
//! algorithms rely on: principal-branch exp/log roundtrips, rigid-group laws, the
//! adjoint homomorphism and covariance conjugation.

use firefly_base::se3::{right_jacobian, se3_exp, se3_log, so3_exp, so3_log};
use firefly_base::{FrameId, RigidTransform};
use nalgebra::{Matrix3, Matrix6, Vector3, Vector6};
use proptest::prelude::*;

/// Principal-branch roundtrips are unique only below a half turn.
const MAX_ANGLE: f64 = std::f64::consts::PI - 1e-6;
const MAX_TRANSLATION: f64 = 1.0e3;

fn unit_axis() -> impl Strategy<Value = Vector3<f64>> {
    (-1.0f64..=1.0, -1.0f64..=1.0, -1.0f64..=1.0).prop_filter_map(
        "a non-degenerate rotation axis",
        |(x, y, z)| {
            let axis = Vector3::new(x, y, z);
            (axis.norm() > 1e-3).then(|| axis.normalize())
        },
    )
}

fn rotation_vector(max_angle: f64) -> impl Strategy<Value = Vector3<f64>> {
    (unit_axis(), 0.0f64..max_angle).prop_map(move |(axis, angle)| axis * angle)
}

fn translation() -> impl Strategy<Value = [f64; 3]> {
    (
        -MAX_TRANSLATION..MAX_TRANSLATION,
        -MAX_TRANSLATION..MAX_TRANSLATION,
        -MAX_TRANSLATION..MAX_TRANSLATION,
    )
        .prop_map(|(x, y, z)| [x, y, z])
}

fn twist() -> impl Strategy<Value = Vector6<f64>> {
    (rotation_vector(MAX_ANGLE), translation()).prop_map(|(rotation, t)| {
        Vector6::new(rotation.x, rotation.y, rotation.z, t[0], t[1], t[2])
    })
}

fn pose(target: FrameId, source: FrameId) -> impl Strategy<Value = RigidTransform> {
    (translation(), unit_axis(), 0.0f64..MAX_ANGLE).prop_map(move |(t, axis, angle)| {
        let half = 0.5 * angle;
        let (sin, cos) = half.sin_cos();
        RigidTransform::from_parts(
            target,
            source,
            t,
            [axis.x * sin, axis.y * sin, axis.z * sin, cos],
        )
        .expect("finite unit quaternion")
    })
}

fn assert_close(actual: f64, expected: f64, tolerance: f64, context: &str) {
    assert!(
        (actual - expected).abs() <= tolerance * (1.0 + expected.abs()),
        "{context}: {actual} != {expected}"
    );
}

proptest! {
    #![proptest_config(ProptestConfig::with_failure_persistence(
        proptest::test_runner::FileFailurePersistence::WithSource("proptest-regressions")
    ))]

    #[test]
    fn so3_exp_is_unit_and_log_inverts_it(omega in rotation_vector(MAX_ANGLE)) {
        let q = so3_exp(&omega);
        prop_assert!((q.norm() - 1.0).abs() < 1e-12, "norm={}", q.norm());
        let recovered = so3_log(&q);
        prop_assert!(
            (recovered - omega).norm() <= 1e-9 * (1.0 + omega.norm()),
            "omega={omega:?} recovered={recovered:?}"
        );
    }

    #[test]
    fn se3_exp_is_rigid_and_log_inverts_it(x in twist()) {
        let transform = se3_exp(&x);
        let rotation = transform.fixed_view::<3, 3>(0, 0);
        prop_assert!((rotation.transpose() * rotation - Matrix3::identity()).norm() < 1e-10);
        prop_assert!((transform.determinant() - 1.0).abs() < 1e-10);
        prop_assert!(
            transform[(3, 0)].abs() + transform[(3, 1)].abs() + transform[(3, 2)].abs()
                + (transform[(3, 3)] - 1.0).abs()
                < 1e-12
        );
        let recovered = se3_log(&transform);
        for axis in 0..6 {
            assert_close(recovered[axis], x[axis], 1e-8, "se3 roundtrip");
        }
    }

    #[test]
    fn right_jacobian_maps_infinitesimal_right_perturbations(x in twist(), delta in twist()) {
        // Keep the perturbation small enough that the first-order relation dominates.
        let delta = delta * 1e-6;
        let inverse = se3_exp(&(-x));
        let measured = se3_log(&(inverse * se3_exp(&(x + delta))));
        let predicted = right_jacobian(&x) * delta;
        prop_assert!(
            (measured - predicted).norm() <= 1e-6 * (1.0 + predicted.norm()),
            "x={x:?} measured={measured:?} predicted={predicted:?}"
        );
    }

    #[test]
    fn rigid_transform_composition_is_associative(
        map_odom in pose(FrameId::MAP, FrameId::ODOM),
        odom_body in pose(FrameId::ODOM, FrameId::BODY),
        body_camera in pose(FrameId::BODY, FrameId::LEFT_CAMERA),
    ) {
        let left = map_odom.compose(&odom_body).unwrap().compose(&body_camera).unwrap();
        let right = map_odom.compose(&odom_body.compose(&body_camera).unwrap()).unwrap();
        prop_assert!((left.matrix() - right.matrix()).norm() < 1e-9 * (1.0 + left.matrix().norm()));
    }

    #[test]
    fn identity_is_neutral_and_inverse_cancels(map_odom in pose(FrameId::MAP, FrameId::ODOM)) {
        let identity = RigidTransform::identity(FrameId::ODOM);
        prop_assert!((map_odom.compose(&identity).unwrap().matrix() - map_odom.matrix()).norm() < 1e-12);
        let identity = RigidTransform::identity(FrameId::MAP);
        prop_assert!((identity.compose(&map_odom).unwrap().matrix() - map_odom.matrix()).norm() < 1e-12);
        let roundtrip = map_odom.compose(&map_odom.inverse()).unwrap();
        prop_assert!((roundtrip.matrix() - nalgebra::Matrix4::identity()).norm() < 1e-12);
    }

    #[test]
    fn matrix_roundtrip_preserves_the_transform(map_body in pose(FrameId::MAP, FrameId::BODY)) {
        let rebuilt = RigidTransform::from_matrix(
            map_body.target(),
            map_body.source(),
            &map_body.matrix(),
        )
        .unwrap();
        prop_assert!((rebuilt.matrix() - map_body.matrix()).norm() < 1e-9 * (1.0 + map_body.matrix().norm()));
    }

    #[test]
    fn adjoint_is_a_group_homomorphism(
        map_odom in pose(FrameId::MAP, FrameId::ODOM),
        odom_body in pose(FrameId::ODOM, FrameId::BODY),
    ) {
        let composed = map_odom.compose(&odom_body).unwrap();
        let expected = map_odom.adjoint() * odom_body.adjoint();
        prop_assert!(
            (composed.adjoint() - expected).norm() <= 1e-9 * (1.0 + expected.norm()),
            "composed={:?} expected={:?}",
            composed.adjoint(),
            expected
        );
    }

    #[test]
    fn tangent_covariance_conjugation_is_invertible(map_body in pose(FrameId::MAP, FrameId::BODY)) {
        let covariance = Matrix6::from_diagonal(&Vector6::new(1.0, 2.0, 3.0, 0.5, 1.5, 2.5));
        let moved = map_body.tangent_covariance(&covariance);
        let restored = map_body.inverse().tangent_covariance(&moved);
        prop_assert!((restored - covariance).norm() <= 1e-9 * covariance.norm());
    }

    #[test]
    fn non_se3_matrices_are_rejected(map_body in pose(FrameId::MAP, FrameId::BODY), scale in 0.5f64..2.0) {
        prop_assume!((scale - 1.0).abs() > 1e-3);
        let mut matrix = map_body.matrix();
        let scaled = matrix.fixed_view::<3, 3>(0, 0).into_owned() * scale;
        matrix.fixed_view_mut::<3, 3>(0, 0).copy_from(&scaled);
        prop_assert!(RigidTransform::from_matrix(FrameId::MAP, FrameId::BODY, &matrix).is_err());
    }
}
