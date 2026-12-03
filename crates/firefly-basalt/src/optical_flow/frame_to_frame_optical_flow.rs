use super::{
    AffineCompact2, KeypointId, OpticalFlowInput, OpticalFlowResult, patch::OpticalFlowPatch,
    patterns::Pattern,
};
use crate::image::image_pyr::{PyramidLevels, SharedImagePyr};
use crate::utils::sophus_utils::so3_inverse;
use crate::utils::sophus_utils::so3_product;
use crate::utils::time_utils::{profile_clock_ns, profile_stage};
use crate::utils::{
    common_types::KeypointsData,
    keypoints::{compute_essential, detect_keypoints},
    vio_config::VioConfig,
};
use firefly_camera_models::calibration::Calibration;
use firefly_camera_models::image::image::Image;
use firefly_error::{Error, ErrorKind, Result};
use nalgebra::{Matrix2, Matrix4, SVector, Vector2, Vector3, Vector4};
use rayon::prelude::*;
use std::{collections::BTreeMap, marker::PhantomData, sync::Arc};

#[cfg(test)]
#[path = "frame_to_frame_tests.rs"]
mod tests;

/// Stateful, frame-to-frame tracking core, separated from queue ownership.
pub struct FrameToFrameOpticalFlow<P: Pattern<f32, N>, const N: usize> {
    frame_counter: usize,
    last_keypoint_id: KeypointId,
    config: VioConfig,
    calib: Calibration<f32>,
    previous: Option<super::TrackedFrame>,
    essential: Matrix4<f32>,
    pattern: PhantomData<P>,
}
impl<P: Pattern<f32, N> + Sync, const N: usize> FrameToFrameOpticalFlow<P, N> {
    /// # Errors
    /// Rejects inconsistent camera arrays or invalid loop/grid parameters.
    pub fn new(config: VioConfig, calib: &Calibration<f64>) -> Result<Self> {
        if calib.intrinsics.is_empty()
            || calib.t_i_c.len() != calib.intrinsics.len()
            || config.optical_flow_levels < 0
            || config.optical_flow_max_iterations < 0
            || config.optical_flow_detection_grid_size <= 0
            || config.optical_flow_skip_frames <= 0
        {
            return Err(Error::new(
                ErrorKind::InvalidArgument,
                "invalid optical-flow calibration or configuration",
            ));
        }
        let essential = if calib.intrinsics.len() > 1 {
            let inverse_rotation = so3_inverse(&calib.t_i_c[0].rotation);
            let relative = nalgebra::Isometry3::from_parts(
                nalgebra::Translation3::from(
                    -(inverse_rotation * calib.t_i_c[0].translation.vector)
                        + inverse_rotation * calib.t_i_c[1].translation.vector,
                ),
                so3_product(&inverse_rotation, &calib.t_i_c[1].rotation),
            );
            compute_essential(&relative).map(|v| v as f32)
        } else {
            Matrix4::zeros()
        };
        Ok(Self {
            frame_counter: 0,
            last_keypoint_id: 0,
            config,
            calib: calib.cast(),
            previous: None,
            essential,
            pattern: PhantomData,
        })
    }

    /// # Errors
    /// Rejects camera-count mismatches and invalid detection image dimensions.
    /// Missing image pointers preserve the upstream early-return behavior.
    /// # Panics
    /// Requires image dimensions large enough for all configured pyramid levels.
    pub fn process_frame(
        &mut self,
        input: Arc<OpticalFlowInput>,
    ) -> Result<Option<Arc<OpticalFlowResult>>> {
        if input.img_data.iter().any(|v| v.img.is_none()) {
            return Ok(None);
        }
        if input.img_data.len() != self.calib.intrinsics.len() {
            return Err(Error::new(
                ErrorKind::InvalidArgument,
                "image count differs from camera calibration",
            ));
        }
        let levels = usize::try_from(self.config.optical_flow_levels).unwrap();
        let begin = profile_clock_ns();
        let pyramid: Vec<_> = input
            .img_data
            .par_iter()
            .map(|v| SharedImagePyr::new(Arc::clone(v.img.as_ref().unwrap()), levels))
            .collect();
        let pyramid_end = profile_stage(input.t_ns, "pyramid", begin);
        let mut next = OpticalFlowResult {
            t_ns: input.t_ns,
            observations: vec![BTreeMap::new(); self.calib.intrinsics.len()],
            input_images: Some(input),
            ..OpticalFlowResult::default()
        };
        if let Some(previous) = self.previous.as_ref() {
            for (i, observations) in next.observations.iter_mut().enumerate() {
                if i == 1 && self.config.optical_flow_rematch_stereo {
                    continue;
                }
                *observations = self.track_points(
                    &previous.pyramid[i],
                    &pyramid[i],
                    &previous.flow.observations[i],
                );
            }
        }
        let temporal_end = profile_stage(next.t_ns, "temporal_track", pyramid_end);
        self.add_points(&mut next, &pyramid)?;
        let add_end = profile_stage(next.t_ns, "add_points", temporal_end);
        self.filter_points(&mut next);
        profile_stage(next.t_ns, "epipolar_filter", add_end);
        let next = Arc::new(next);
        self.previous = (next.t_ns >= 0).then(|| super::TrackedFrame {
            pyramid,
            flow: Arc::clone(&next),
        });
        let publish = self
            .frame_counter
            .is_multiple_of(usize::try_from(self.config.optical_flow_skip_frames).unwrap());
        self.frame_counter += 1;
        Ok(publish.then_some(next))
    }

    #[must_use]
    pub fn track_points(
        &self,
        first: &impl PyramidLevels,
        second: &impl PyramidLevels,
        transforms: &BTreeMap<KeypointId, AffineCompact2>,
    ) -> BTreeMap<KeypointId, AffineCompact2> {
        transforms
            .par_iter()
            .filter_map(|(&id, &source)| {
                let mut target = source;
                if !self.track_point(first, second, &source, &mut target) {
                    return None;
                }
                let mut recovered = target;
                if !self.track_point(second, first, &target, &mut recovered) {
                    return None;
                }
                ((source.translation - recovered.translation).norm_squared()
                    < self.config.optical_flow_max_recovered_dist2)
                    .then_some((id, target))
            })
            .collect()
    }

    #[must_use]
    pub fn track_point(
        &self,
        old_pyramid: &impl PyramidLevels,
        pyramid: &impl PyramidLevels,
        old_transform: &AffineCompact2,
        transform: &mut AffineCompact2,
    ) -> bool {
        transform.linear = Matrix2::identity();
        let mut valid = true;
        for level in (0..=self.config.optical_flow_levels).rev() {
            if !valid {
                break;
            }
            let scale = (1_i32 << level) as f32;
            transform.translation /= scale;
            let patch = OpticalFlowPatch::<f32, P, N>::new(
                &old_pyramid.lvl(level as usize),
                &(old_transform.translation / scale),
            );
            valid &= patch.valid;
            if valid {
                valid &= self.track_point_at_level(&pyramid.lvl(level as usize), &patch, transform);
            }
            transform.translation *= scale;
        }
        transform.linear = old_transform.linear * transform.linear;
        valid
    }

    #[must_use]
    pub fn track_point_at_level(
        &self,
        image: &Image<'_, u16>,
        patch: &OpticalFlowPatch<f32, P, N>,
        transform: &mut AffineCompact2,
    ) -> bool {
        let mut valid = true;
        for _ in 0..self.config.optical_flow_max_iterations {
            if !valid {
                break;
            }
            let mut transformed = transform.linear * P::pattern2();
            for mut p in transformed.column_iter_mut() {
                p += transform.translation;
            }
            let mut residual = SVector::zeros();
            valid &= patch.residual(image, &transformed, &mut residual);
            if valid {
                let increment = super::patch::patch_increment(&patch.h_se2_inv_j_se2_t, &residual);
                valid &= increment.iter().all(|v| v.is_finite()) && increment.amax() < 1e6;
                if valid {
                    let update = se2_exp(&increment);
                    apply_se2_update(transform, &update);
                    valid &= image.in_bounds(&transform.translation, 2.0);
                }
            }
        }
        valid
    }

    fn add_points(
        &mut self,
        result: &mut OpticalFlowResult,
        pyramid: &[impl PyramidLevels],
    ) -> Result<()> {
        let begin = profile_clock_ns();
        let existing: Vec<Vector2<f64>> = result.observations[0]
            .values()
            .map(|t| t.translation.map(f64::from))
            .collect();
        let mut keypoints = KeypointsData::default();
        detect_keypoints(
            &pyramid[0].lvl(0),
            &mut keypoints,
            usize::try_from(self.config.optical_flow_detection_grid_size).unwrap(),
            1,
            &existing,
        )?;
        let detection_end = profile_stage(result.t_ns, "detect_keypoints", begin);
        let mut new_points = BTreeMap::new();
        for p in keypoints.corners {
            let transform = AffineCompact2 {
                translation: p.map(|v| v as f32),
                ..AffineCompact2::default()
            };
            result.observations[0].insert(self.last_keypoint_id, transform);
            if !self.config.optical_flow_rematch_stereo {
                new_points.insert(self.last_keypoint_id, transform);
            }
            self.last_keypoint_id += 1;
        }
        if self.calib.intrinsics.len() > 1 {
            let sources = if self.config.optical_flow_rematch_stereo {
                &result.observations[0]
            } else {
                &new_points
            };
            let stereo = self.track_points(&pyramid[0], &pyramid[1], sources);
            result.observations[1].extend(stereo);
        }
        profile_stage(result.t_ns, "stereo_new", detection_end);
        Ok(())
    }

    fn filter_points(&self, result: &mut OpticalFlowResult) {
        if self.calib.intrinsics.len() < 2 {
            return;
        }
        let mut remove = Vec::new();
        for (&id, transform1) in &result.observations[1] {
            if let Some(transform0) = result.observations[0].get(&id) {
                let mut a = Vector4::zeros();
                let mut b = Vector4::zeros();
                let first =
                    self.calib.intrinsics[0].unproject(&transform0.translation, &mut a, None);
                let second =
                    self.calib.intrinsics[1].unproject(&transform1.translation, &mut b, None);
                if !first
                    || !second
                    || f64::from(a.dot(&(self.essential * b)).abs())
                        > f64::from(self.config.optical_flow_epipolar_error)
                {
                    remove.push(id);
                }
            }
        }
        for id in remove {
            result.observations[1].remove(&id);
        }
    }
}

pub(super) fn se2_exp(increment: &Vector3<f32>) -> AffineCompact2 {
    let theta = increment.z;
    let (sin, cos) = theta.sin_cos();
    // SO2::exp constructs SO2(real,imag), whose constructor normalizes.
    let norm = cos.hypot(sin);
    let (sin, cos) = (sin / norm, cos / norm);
    let (sin_by_theta, one_minus_cos_by_theta) = if theta.abs() < 1e-5 {
        let squared = theta * theta;
        (
            1.0 - (1.0 / 6.0) * squared,
            0.5 * theta - (1.0 / 24.0) * theta * squared,
        )
    } else {
        (sin / theta, (1.0 - cos) / theta)
    };
    AffineCompact2 {
        linear: Matrix2::new(cos, -sin, sin, cos),
        translation: Vector2::new(
            sin_by_theta * increment.x - one_minus_cos_by_theta * increment.y,
            one_minus_cos_by_theta * increment.x + sin_by_theta * increment.y,
        ),
    }
}

/// Original `AffineCompact2 *= SE2::matrix()` multiplies the full homogeneous
/// matrix. Preserve its three-term scalar reduction for the translation.
pub(super) fn apply_se2_update(transform: &mut AffineCompact2, update: &AffineCompact2) {
    for row in 0..2 {
        transform.translation[row] = transform.linear[(row, 0)] * update.translation.x
            + (transform.linear[(row, 1)] * update.translation.y + transform.translation[row]);
    }
    transform.linear *= update.linear;
}
