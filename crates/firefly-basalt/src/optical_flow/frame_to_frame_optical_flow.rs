use super::{
    AffineCompact2, KeypointId, OpticalFlowInput, OpticalFlowResult,
    patch::{CoarsePatch16, OpticalFlowPatch, PatchTile},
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
use nalgebra::{Matrix2, Matrix4, Vector2, Vector3, Vector4};
use rayon::prelude::*;
use std::{
    collections::{BTreeMap, HashMap},
    marker::PhantomData,
    sync::Arc,
};

#[cfg(test)]
#[path = "frame_to_frame_tests.rs"]
mod tests;

struct TrackPatches<P: Pattern<f32, N>, const N: usize> {
    coarse: Vec<CoarsePatch16>,
    fine: Option<OpticalFlowPatch<f32, P, N>>,
}

impl<P: Pattern<f32, N>, const N: usize> Default for TrackPatches<P, N> {
    fn default() -> Self {
        Self {
            coarse: Vec::new(),
            fine: None,
        }
    }
}

type PatchCache<P, const N: usize> = HashMap<KeypointId, TrackPatches<P, N>>;

/// Stateful, frame-to-frame tracking core, separated from queue ownership.
pub struct FrameToFrameOpticalFlow<P: Pattern<f32, N>, const N: usize> {
    frame_counter: usize,
    last_keypoint_id: KeypointId,
    config: VioConfig,
    calib: Calibration<f32>,
    previous: Option<super::TrackedFrame>,
    previous_patches: Vec<PatchCache<P, N>>,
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
        let num_cams = calib.intrinsics.len();
        Ok(Self {
            frame_counter: 0,
            last_keypoint_id: 0,
            config,
            calib: calib.cast(),
            previous: None,
            previous_patches: (0..num_cams).map(|_| HashMap::new()).collect(),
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
        let use_parallel = rayon::current_num_threads() > 2;
        let pyramid: Vec<_> = if use_parallel {
            input
                .img_data
                .par_iter()
                .map(|v| SharedImagePyr::new(Arc::clone(v.img.as_ref().unwrap()), levels))
                .collect()
        } else {
            input
                .img_data
                .iter()
                .map(|v| SharedImagePyr::new(Arc::clone(v.img.as_ref().unwrap()), levels))
                .collect()
        };
        let pyramid_end = profile_stage(input.t_ns, "pyramid", begin);
        let num_cams = self.calib.intrinsics.len();
        let mut next = OpticalFlowResult {
            t_ns: input.t_ns,
            observations: vec![BTreeMap::new(); num_cams],
            input_images: Some(input),
            ..OpticalFlowResult::default()
        };
        let mut current_patches: Vec<PatchCache<P, N>> =
            (0..num_cams).map(|_| HashMap::new()).collect();
        if let Some(previous) = self.previous.as_ref() {
            for (i, observations) in next.observations.iter_mut().enumerate() {
                if i == 1 && self.config.optical_flow_rematch_stereo {
                    continue;
                }
                let (tracked, built) = self.track_points_cached(
                    &previous.pyramid[i],
                    &pyramid[i],
                    &previous.flow.observations[i],
                    Some(&self.previous_patches[i]),
                    true,
                );
                *observations = tracked;
                current_patches[i] = built;
            }
        }
        let temporal_end = profile_stage(next.t_ns, "temporal_track", pyramid_end);
        self.add_points(&mut next, &pyramid, &mut current_patches)?;
        let add_end = profile_stage(next.t_ns, "add_points", temporal_end);
        self.filter_points(&mut next);
        profile_stage(next.t_ns, "epipolar_filter", add_end);
        let next = Arc::new(next);
        if next.t_ns >= 0 {
            self.previous = Some(super::TrackedFrame {
                pyramid,
                flow: Arc::clone(&next),
            });
            self.previous_patches = current_patches;
        } else {
            self.previous = None;
            for cache in &mut self.previous_patches {
                cache.clear();
            }
        }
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
        self.track_points_cached(first, second, transforms, None, false)
            .0
    }

    fn track_points_cached(
        &self,
        first: &impl PyramidLevels,
        second: &impl PyramidLevels,
        transforms: &BTreeMap<KeypointId, AffineCompact2>,
        first_cache: Option<&PatchCache<P, N>>,
        retain_second_cache: bool,
    ) -> (BTreeMap<KeypointId, AffineCompact2>, PatchCache<P, N>) {
        let track_one = |(&id, &source): (&KeypointId, &AffineCompact2)| {
            let mut target = source;
            let cached = first_cache.and_then(|c| c.get(&id));
            if !self.track_point_with_patches(first, second, &source, &mut target, cached, None) {
                return None;
            }
            let mut recovered = target;
            let mut second_patches = retain_second_cache.then(TrackPatches::default);
            if !self.track_point_with_patches(
                second,
                first,
                &target,
                &mut recovered,
                None,
                second_patches.as_mut(),
            ) {
                return None;
            }
            ((source.translation - recovered.translation).norm_squared()
                < self.config.optical_flow_max_recovered_dist2)
                .then_some((id, target, second_patches))
        };

        let threads = rayon::current_num_threads();
        let results: Vec<_> = if threads >= 2 && transforms.len() >= 32 {
            let items: Vec<(KeypointId, AffineCompact2)> =
                transforms.iter().map(|(&id, &t)| (id, t)).collect();
            let chunk = items.len().div_ceil(threads).max(1);
            items
                .par_chunks(chunk)
                .flat_map_iter(|slice| {
                    slice
                        .iter()
                        .filter_map(|(id, source)| track_one((id, source)))
                })
                .collect()
        } else {
            transforms.iter().filter_map(track_one).collect()
        };

        let mut tracked = BTreeMap::new();
        let mut cache = if retain_second_cache {
            HashMap::with_capacity(results.len())
        } else {
            HashMap::new()
        };
        for (id, target, patches) in results {
            tracked.insert(id, target);
            if let Some(patches) = patches {
                cache.insert(id, patches);
            }
        }
        (tracked, cache)
    }

    #[must_use]
    pub fn track_point(
        &self,
        old_pyramid: &impl PyramidLevels,
        pyramid: &impl PyramidLevels,
        old_transform: &AffineCompact2,
        transform: &mut AffineCompact2,
    ) -> bool {
        self.track_point_with_patches(old_pyramid, pyramid, old_transform, transform, None, None)
    }

    fn track_point_with_patches(
        &self,
        old_pyramid: &impl PyramidLevels,
        pyramid: &impl PyramidLevels,
        old_transform: &AffineCompact2,
        transform: &mut AffineCompact2,
        cached_patches: Option<&TrackPatches<P, N>>,
        mut out_patches: Option<&mut TrackPatches<P, N>>,
    ) -> bool {
        transform.linear = Matrix2::identity();
        let num_levels = usize::try_from(self.config.optical_flow_levels).unwrap() + 1;
        if let Some(out) = out_patches.as_deref_mut() {
            out.coarse.clear();
            out.coarse.reserve(num_levels.saturating_sub(1));
            out.fine = None;
        }
        let mut valid = true;
        for level in (0..num_levels).rev() {
            if !valid {
                break;
            }
            let scale = (1_i32 << level) as f32;
            transform.translation /= scale;
            if level > 0 {
                let coarse_idx = num_levels - 1 - level;
                let max_iter = self.config.optical_flow_max_iterations.min(4);
                if let Some(patch) = cached_patches
                    .and_then(|c| c.coarse.get(coarse_idx))
                    .filter(|p| p.valid)
                {
                    valid &= patch.track(
                        &pyramid.lvl(level),
                        &mut transform.translation,
                        max_iter,
                        1e-2,
                    );
                } else {
                    let patch = CoarsePatch16::new(
                        &old_pyramid.lvl(level),
                        old_transform.translation / scale,
                        P::max_coord() > 4.0,
                    );
                    if patch.valid {
                        valid &= patch.track(
                            &pyramid.lvl(level),
                            &mut transform.translation,
                            max_iter,
                            1e-2,
                        );
                    } else {
                        // Border fallback: use the full Pattern patch which handles partial masks.
                        let full = OpticalFlowPatch::<f32, P, N>::new(
                            &old_pyramid.lvl(level),
                            &(old_transform.translation / scale),
                        );
                        valid &= full.valid;
                        if valid {
                            valid &= Self::track_point_at_level_fast(
                                &pyramid.lvl(level),
                                &full,
                                transform,
                                max_iter,
                                1e-2,
                            );
                        }
                    }
                    if valid && let Some(out) = out_patches.as_deref_mut() {
                        out.coarse.push(patch);
                    }
                }
            } else if let Some(patch) = cached_patches.and_then(|c| c.fine.as_ref()) {
                valid &= patch.valid;
                if valid {
                    valid &= Self::track_point_at_level_fast(
                        &pyramid.lvl(0),
                        patch,
                        transform,
                        self.config.optical_flow_max_iterations,
                        1e-5,
                    );
                }
            } else {
                let patch = OpticalFlowPatch::<f32, P, N>::new(
                    &old_pyramid.lvl(0),
                    &old_transform.translation,
                );
                valid &= patch.valid;
                if valid {
                    valid &= Self::track_point_at_level_fast(
                        &pyramid.lvl(0),
                        &patch,
                        transform,
                        self.config.optical_flow_max_iterations,
                        1e-5,
                    );
                }
                if valid && let Some(out) = out_patches.as_deref_mut() {
                    out.fine = Some(patch);
                }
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
        Self::track_point_at_level_fast(
            image,
            patch,
            transform,
            self.config.optical_flow_max_iterations,
            1e-4,
        )
    }

    #[inline]
    fn track_point_at_level_fast(
        image: &Image<'_, u16>,
        patch: &OpticalFlowPatch<f32, P, N>,
        transform: &mut AffineCompact2,
        max_iterations: i32,
        tol_sq: f32,
    ) -> bool {
        let pattern = P::pattern2();
        let pat = pattern.as_slice();
        let max_x = image.w as f32 - 3.0;
        let max_y = image.h as f32 - 3.0;
        let mut tile = PatchTile::new();
        for _ in 0..max_iterations {
            let m00 = transform.linear[(0, 0)];
            let m01 = transform.linear[(0, 1)];
            let m10 = transform.linear[(1, 0)];
            let m11 = transform.linear[(1, 1)];
            let tx = transform.translation.x;
            let ty = transform.translation.y;
            let Some(increment) =
                patch.fused_increment_affine(image, pat, &mut tile, m00, m01, m10, m11, tx, ty)
            else {
                return false;
            };
            if !(increment.x.is_finite()
                && increment.y.is_finite()
                && increment.z.is_finite()
                && increment.amax() < 1e6)
            {
                return false;
            }
            let update = se2_exp(&increment);
            apply_se2_update(transform, &update);
            let nx = transform.translation.x;
            let ny = transform.translation.y;
            if !(2.0 <= nx && nx < max_x && 2.0 <= ny && ny < max_y) {
                return false;
            }
            if increment.x * increment.x + increment.y * increment.y < tol_sq
                && increment.z.abs() < 5e-3
            {
                break;
            }
        }
        true
    }

    fn add_points(
        &mut self,
        result: &mut OpticalFlowResult,
        pyramid: &[impl PyramidLevels],
        current_patches: &mut [PatchCache<P, N>],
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
            let (sources, first_cache) = if self.config.optical_flow_rematch_stereo {
                (&result.observations[0], Some(&current_patches[0]))
            } else {
                (&new_points, None)
            };
            let retain_right = !self.config.optical_flow_rematch_stereo;
            let (stereo, right_patches) = self.track_points_cached(
                &pyramid[0],
                &pyramid[1],
                sources,
                first_cache,
                retain_right,
            );
            result.observations[1].extend(stereo);
            if retain_right {
                current_patches[1].extend(right_patches);
            }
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

#[inline]
pub(super) fn se2_exp(increment: &Vector3<f32>) -> AffineCompact2 {
    let theta = increment.z;
    let (sin, cos) = theta.sin_cos();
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
