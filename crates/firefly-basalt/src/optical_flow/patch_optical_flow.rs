use super::frame_to_frame_optical_flow::se2_exp;
use super::{
    AffineCompact2, KeypointId, OpticalFlowInput, OpticalFlowResult, patch::OpticalFlowPatch,
    patterns::Pattern,
};
use crate::image::image_pyr::{PyramidLevels, SharedImagePyr};
use crate::utils::sophus_utils::so3_inverse;
use crate::utils::sophus_utils::so3_product;
use crate::utils::{
    common_types::KeypointsData,
    keypoints::{compute_essential, detect_keypoints},
    vio_config::VioConfig,
};
use firefly_camera_models::calibration::Calibration;
use firefly_camera_models::image::image::Image;
use firefly_error::{Error, ErrorKind, Result};
use nalgebra::{Matrix4, SVector, Vector2, Vector4};
use rayon::prelude::*;
use std::{collections::BTreeMap, marker::PhantomData, sync::Arc};

/// Tracks against patches retained from each feature's initial frame.
pub struct PatchOpticalFlow<P: Pattern<f32, N>, const N: usize> {
    frame_counter: usize,
    last_keypoint_id: KeypointId,
    config: VioConfig,
    calib: Calibration<f64>,
    patches: BTreeMap<KeypointId, Vec<OpticalFlowPatch<f32, P, N>>>,
    previous: Option<super::TrackedFrame>,
    essential: Matrix4<f64>,
    pattern: PhantomData<P>,
}
impl<P: Pattern<f32, N> + Sync, const N: usize> PatchOpticalFlow<P, N> {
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
            compute_essential(&relative)
        } else {
            Matrix4::zeros()
        };
        Ok(Self {
            frame_counter: 0,
            last_keypoint_id: 0,
            config,
            calib: calib.clone(),
            patches: BTreeMap::new(),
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
        let pyramid: Vec<_> = input
            .img_data
            .iter()
            .map(|v| SharedImagePyr::new(Arc::clone(v.img.as_ref().unwrap()), levels))
            .collect();
        let mut next = OpticalFlowResult {
            t_ns: input.t_ns,
            observations: vec![BTreeMap::new(); self.calib.intrinsics.len()],
            input_images: Some(input),
            ..OpticalFlowResult::default()
        };
        if let Some(previous) = self.previous.as_ref() {
            for (i, observations) in next.observations.iter_mut().enumerate() {
                *observations = self.track_points(
                    &previous.pyramid[i],
                    &pyramid[i],
                    &previous.flow.observations[i],
                );
            }
        }
        self.add_points(&mut next, &pyramid)?;
        self.filter_points(&mut next);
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
                if !self.track_point(second, &self.patches[&id], &mut target) {
                    return None;
                }
                let mut recovered = target;
                if !self.track_point(first, &self.patches[&id], &mut recovered) {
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
        pyramid: &impl PyramidLevels,
        patches: &[OpticalFlowPatch<f32, P, N>],
        transform: &mut AffineCompact2,
    ) -> bool {
        let mut valid = true;
        for level in (0..=self.config.optical_flow_levels).rev() {
            if !valid {
                break;
            }
            let scale = (1_i32 << level) as f32;
            transform.translation /= scale;
            let patch = &patches[level as usize];
            valid &= patch.valid;
            if valid {
                valid &= self.track_point_at_level(&pyramid.lvl(level as usize), patch, transform);
            }
            transform.translation *= scale;
        }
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
                    super::frame_to_frame_optical_flow::apply_se2_update(transform, &update);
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
        let mut new_points = BTreeMap::new();
        for p in keypoints.corners {
            let position = p.map(|v| v as f32);
            self.patches.insert(
                self.last_keypoint_id,
                (0..=self.config.optical_flow_levels)
                    .map(|level| {
                        OpticalFlowPatch::<f32, P, N>::new(
                            &pyramid[0].lvl(level as usize),
                            &(position / ((1_i32 << level) as f32)),
                        )
                    })
                    .collect(),
            );
            let transform = AffineCompact2 {
                translation: p.map(|v| v as f32),
                ..AffineCompact2::default()
            };
            result.observations[0].insert(self.last_keypoint_id, transform);
            new_points.insert(self.last_keypoint_id, transform);
            self.last_keypoint_id += 1;
        }
        if self.calib.intrinsics.len() > 1 {
            let stereo = self.track_points(&pyramid[0], &pyramid[1], &new_points);
            for (id, transform) in stereo {
                result.observations[1].entry(id).or_insert(transform);
            }
        }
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
                let first = self.calib.intrinsics[0].unproject(
                    &transform0.translation.map(f64::from),
                    &mut a,
                    None,
                );
                let second = self.calib.intrinsics[1].unproject(
                    &transform1.translation.map(f64::from),
                    &mut b,
                    None,
                );
                if !first
                    || !second
                    || a.dot(&(self.essential * b)).abs()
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
