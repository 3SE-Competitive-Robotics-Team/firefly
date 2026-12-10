use crate::utils::sophus_utils::hat;
use crate::utils::sophus_utils::so3_inverse;
use crate::utils::sophus_utils::so3_matrix;
use crate::utils::sophus_utils::so3_product;
use crate::vi_estimator::landmark_database::Keypoint;
use firefly_camera_models::camera::generic_camera::GenericCamera;
use firefly_camera_models::camera::stereographic_param::StereographicParam;
use firefly_camera_models::scalar::BasaltScalar;
use nalgebra::{Isometry3, Matrix4, SMatrix, Translation3, Vector2, Vector4};

fn inverse<S: BasaltScalar>(pose: &Isometry3<S>) -> Isometry3<S> {
    let rotation = so3_inverse(&pose.rotation);
    Isometry3::from_parts(
        Translation3::from(rotation * (-pose.translation.vector)),
        rotation,
    )
}
fn product<S: BasaltScalar>(left: &Isometry3<S>, right: &Isometry3<S>) -> Isometry3<S> {
    Isometry3::from_parts(
        Translation3::from(left.translation.vector + left.rotation * right.translation.vector),
        so3_product(&left.rotation, &right.rotation),
    )
}

/// Host-to-target camera transform and derivatives of its left increment.
#[must_use]
pub fn compute_rel_pose<S: BasaltScalar>(
    world_host: &Isometry3<S>,
    host_camera: &Isometry3<S>,
    world_target: &Isometry3<S>,
    target_camera: &Isometry3<S>,
    host_jacobian: Option<&mut SMatrix<S, 6, 6>>,
    target_jacobian: Option<&mut SMatrix<S, 6, 6>>,
) -> Isometry3<S> {
    let camera_inverse = inverse(target_camera);
    let target_inverse = so3_inverse(&world_target.rotation);
    let relative = Isometry3::from_parts(
        Translation3::from(
            target_inverse * (world_host.translation.vector - world_target.translation.vector),
        ),
        so3_product(&target_inverse, &world_host.rotation),
    );
    let intermediate = product(&camera_inverse, &relative);
    let result = product(&intermediate, host_camera);
    for (output, world, transform, negative) in [
        (host_jacobian, world_host, &intermediate, false),
        (target_jacobian, world_target, &camera_inverse, true),
    ] {
        if let Some(output) = output {
            // adjoint(transform) * diag(R_w^T, R_w^T) is block upper triangular:
            //   [ ±M,  ±hat(t) * M ]
            //   [  0,  ±M          ]
            // where M = R_transform * R_world^T (avoids two 6×6 dense multiplications).
            let r_t = so3_matrix(&transform.rotation);
            let r_w_inv = so3_matrix(&so3_inverse(&world.rotation));
            let m = if negative {
                -(r_t * r_w_inv)
            } else {
                r_t * r_w_inv
            };
            let top_right = hat(&transform.translation.vector) * m;
            *output = SMatrix::<S, 6, 6>::zeros();
            output.fixed_view_mut::<3, 3>(0, 0).copy_from(&m);
            output.fixed_view_mut::<3, 3>(0, 3).copy_from(&top_right);
            output.fixed_view_mut::<3, 3>(3, 3).copy_from(&m);
        }
    }
    result
}

/// Reprojection residual and analytic derivatives in inverse-distance coordinates.
/// Invalid projections leave derivative outputs unchanged; `projection[3]` is preserved.
#[expect(
    clippy::too_many_arguments,
    reason = "Preserves the upstream optional Jacobian interface"
)]
pub fn linearize_point<S: BasaltScalar>(
    observation: &Vector2<S>,
    point: &Keypoint<S>,
    transform: &Matrix4<S>,
    camera: &GenericCamera<S>,
    residual: &mut Vector2<S>,
    pose_jacobian: Option<&mut SMatrix<S, 2, 6>>,
    point_jacobian: Option<&mut SMatrix<S, 2, 3>>,
    projection: Option<&mut Vector4<S>>,
) -> bool {
    let mut unprojection_jacobian = SMatrix::<S, 4, 2>::zeros();
    let mut host = StereographicParam::unproject(
        &point.direction,
        point_jacobian
            .is_some()
            .then_some(&mut unprojection_jacobian),
    );
    host[3] = point.inv_dist;
    linearize_point_precomputed(
        observation,
        &host,
        &unprojection_jacobian,
        transform,
        camera,
        residual,
        pose_jacobian,
        point_jacobian,
        projection,
    )
}

/// Reprojection residual and analytic derivatives using a precomputed host ray and
/// stereographic unprojection Jacobian for the landmark.
#[expect(
    clippy::too_many_arguments,
    reason = "Matches the linearize_point optional Jacobian interface"
)]
pub(crate) fn linearize_point_precomputed<S: BasaltScalar>(
    observation: &Vector2<S>,
    host: &Vector4<S>,
    unprojection_jacobian: &SMatrix<S, 4, 2>,
    transform: &Matrix4<S>,
    camera: &GenericCamera<S>,
    residual: &mut Vector2<S>,
    pose_jacobian: Option<&mut SMatrix<S, 2, 6>>,
    point_jacobian: Option<&mut SMatrix<S, 2, 3>>,
    projection: Option<&mut Vector4<S>>,
) -> bool {
    let need_camera_jac = pose_jacobian.is_some() || point_jacobian.is_some();
    let target = transform * host;
    let mut camera_jacobian = SMatrix::<S, 2, 4>::zeros();
    let valid = camera.project(
        &target,
        residual,
        need_camera_jac.then_some(&mut camera_jacobian),
    );
    if !valid || !residual.iter().all(nalgebra::ComplexField::is_finite) {
        return false;
    }
    if let Some(projection) = projection {
        projection.fixed_rows_mut::<2>(0).copy_from(residual);
        projection[2] = target[3] / target.fixed_rows::<3>(0).norm();
    }
    *residual -= observation;
    if let Some(output) = pose_jacobian {
        let c3 = camera_jacobian.fixed_view::<2, 3>(0, 0);
        let inv_dist = host[3];
        output
            .fixed_view_mut::<2, 3>(0, 0)
            .copy_from(&(c3 * inv_dist));
        let tx = target[0];
        let ty = target[1];
        let tz = target[2];
        // -c3 * hat(target[0..3]):
        // hat(t) = [[0, -tz, ty], [tz, 0, -tx], [-ty, tx, 0]]
        for r in 0..2 {
            let c0 = c3[(r, 0)];
            let c1 = c3[(r, 1)];
            let c2 = c3[(r, 2)];
            output[(r, 3)] = c2 * ty - c1 * tz;
            output[(r, 4)] = c0 * tz - c2 * tx;
            output[(r, 5)] = c1 * tx - c0 * ty;
        }
    }
    if let Some(output) = point_jacobian {
        let c3 = camera_jacobian.fixed_view::<2, 3>(0, 0);
        let tu =
            transform.fixed_view::<3, 3>(0, 0) * unprojection_jacobian.fixed_view::<3, 2>(0, 0);
        output.fixed_view_mut::<2, 2>(0, 0).copy_from(&(c3 * tu));
        let col2 =
            c3 * transform.fixed_view::<3, 1>(0, 3) + camera_jacobian.column(3) * transform[(3, 3)];
        output.set_column(2, &col2);
    }
    true
}
