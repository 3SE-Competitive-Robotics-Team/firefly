use super::{
    imu_block::ImuBlock,
    landmark_block::RelPoseLin,
    landmark_block_abs_dynamic::{GramScratch, LandmarkBlockAbsDynamic},
    linearization_base::{Linearization, Options},
};
use crate::{
    optimization::accumulator::DenseAccumulator,
    utils::{
        ba_utils::compute_rel_pose,
        imu_types::{AbsOrderMap, ImuLinData, MargLinData},
    },
    vi_estimator::ba_base::BundleAdjustmentBase,
};
use firefly_camera_models::observation::TimeCamId;
use firefly_camera_models::scalar::BasaltScalar;
use nalgebra::{DMatrix, DVector, Matrix4, SMatrix};
use rayon::prelude::*;
use std::collections::{BTreeSet, HashMap, HashSet};
use std::sync::OnceLock;

pub struct LinearizationAbsQr<'a, S: BasaltScalar, const POSE_SIZE: usize> {
    landmark_blocks: Vec<LandmarkBlockAbsDynamic<S, POSE_SIZE>>,
    landmark_offsets: Vec<usize>,
    imu_blocks: Vec<ImuBlock<'a, S>>,
    frame_pairs: Vec<(TimeCamId, TimeCamId)>,
    relative_pose_lin: Vec<RelPoseLin<S>>,
    order: &'a AbsOrderMap,
    marginalization: Option<&'a MargLinData<S>>,
    prior_normal: OnceLock<DMatrix<S>>,
    pose_damping: S,
    pose_damping_sqrt: S,
    marg_scaling: DVector<S>,
    num_cameras: usize,
    num_rows: usize,
}
impl<'a, S: BasaltScalar, const POSE_SIZE: usize> LinearizationAbsQr<'a, S, POSE_SIZE> {
    #[must_use]
    #[expect(
        clippy::too_many_arguments,
        reason = "Original linearization factory inputs"
    )]
    /// # Panics
    /// Requires matching robust-loss settings, a host in the ordering, and valid observation links.
    pub fn new(
        estimator: &BundleAdjustmentBase<S>,
        order: &'a AbsOrderMap,
        options: Options<S>,
        marginalization: Option<&'a MargLinData<S>>,
        imu: Option<&'a ImuLinData<'a, S>>,
        used_frames: Option<&BTreeSet<i64>>,
        lost_landmarks: Option<&HashSet<usize>>,
        _last_state_to_marg: i64,
    ) -> Self {
        assert_eq!(options.lb_options.huber_parameter, estimator.huber_thresh);
        assert_eq!(options.lb_options.obs_std_dev, estimator.obs_std_dev);
        let mut frame_pairs = Vec::new();
        let mut pair_indices = HashMap::new();
        for (&host, targets) in estimator.lmdb.observations() {
            assert!(!targets.is_empty());
            for (&target, observations) in targets {
                assert!(!observations.is_empty());
                pair_indices.insert((host, target), frame_pairs.len());
                frame_pairs.push((host, target));
            }
        }
        let use_parallel = rayon::current_num_threads() > 2;
        let landmark_blocks: Vec<_> = if use_parallel {
            estimator
                .lmdb
                .landmarks()
                .par_iter()
                .filter(|(id, point)| {
                    used_frames.is_none() && lost_landmarks.is_none()
                        || used_frames
                            .is_some_and(|frames| frames.contains(&point.host_kf_id.frame_id))
                        || lost_landmarks.is_some_and(|lost| lost.contains(id))
                })
                .map(|(&id, point)| {
                    LandmarkBlockAbsDynamic::new(
                        id,
                        point,
                        &pair_indices,
                        order,
                        options.lb_options,
                    )
                })
                .collect()
        } else {
            estimator
                .lmdb
                .landmarks()
                .iter()
                .filter(|(id, point)| {
                    used_frames.is_none() && lost_landmarks.is_none()
                        || used_frames
                            .is_some_and(|frames| frames.contains(&point.host_kf_id.frame_id))
                        || lost_landmarks.is_some_and(|lost| lost.contains(id))
                })
                .map(|(&id, point)| {
                    LandmarkBlockAbsDynamic::new(
                        id,
                        point,
                        &pair_indices,
                        order,
                        options.lb_options,
                    )
                })
                .collect()
        };
        let mut num_rows = 0;
        let landmark_offsets = landmark_blocks
            .iter()
            .map(|block| {
                let start = num_rows;
                num_rows += block.num_q2_rows();
                start
            })
            .collect();
        let imu_blocks = imu.map_or_else(Vec::new, |data| {
            data.imu_meas
                .values()
                .map(|measurement| ImuBlock::new(measurement, data, order))
                .collect()
        });
        Self {
            landmark_blocks,
            landmark_offsets,
            imu_blocks,
            relative_pose_lin: vec![
                RelPoseLin {
                    t_t_h: Matrix4::zeros(),
                    d_rel_d_h: SMatrix::zeros(),
                    d_rel_d_t: SMatrix::zeros(),
                };
                frame_pairs.len()
            ],
            frame_pairs,
            order,
            marginalization,
            prior_normal: OnceLock::new(),
            pose_damping: S::zero(),
            pose_damping_sqrt: S::zero(),
            marg_scaling: DVector::zeros(0),
            num_cameras: estimator.frame_poses.len(),
            num_rows,
        }
    }
}

impl<S: BasaltScalar, const POSE_SIZE: usize> Linearization<S, POSE_SIZE>
    for LinearizationAbsQr<'_, S, POSE_SIZE>
{
    fn linearize_problem(&mut self, estimator: &BundleAdjustmentBase<S>) -> (S, bool) {
        self.pose_damping = S::zero();
        self.pose_damping_sqrt = S::zero();
        self.marg_scaling = DVector::zeros(0);
        for (&(host, target), relative) in self.frame_pairs.iter().zip(&mut self.relative_pose_lin)
        {
            if host == target {
                relative.t_t_h = Matrix4::identity();
                relative.d_rel_d_h.fill(S::zero());
                relative.d_rel_d_t.fill(S::zero());
            } else {
                let host_state = estimator.pose_linearization_at(host.frame_id);
                let target_state = estimator.pose_linearization_at(target.frame_id);
                let mut pose = compute_rel_pose(
                    host_state.pose_lin(),
                    &estimator.calib.t_i_c[host.cam_id],
                    target_state.pose_lin(),
                    &estimator.calib.t_i_c[target.cam_id],
                    Some(&mut relative.d_rel_d_h),
                    Some(&mut relative.d_rel_d_t),
                );
                if host_state.is_linearized() || target_state.is_linearized() {
                    pose = compute_rel_pose(
                        host_state.pose(),
                        &estimator.calib.t_i_c[host.cam_id],
                        target_state.pose(),
                        &estimator.calib.t_i_c[target.cam_id],
                        None,
                        None,
                    );
                }
                relative.t_t_h = crate::utils::sophus_utils::se3_matrix(&pose);
            }
        }
        let threads = rayon::current_num_threads();
        let (mut error, valid) = if threads >= 2 && self.landmark_blocks.len() >= 48 {
            let chunk = self.landmark_blocks.len().div_ceil(threads).max(1);
            self.landmark_blocks
                .par_chunks_mut(chunk)
                .map(|blocks| {
                    let mut sum = S::zero();
                    let mut all_valid = true;
                    for block in blocks {
                        sum += block.linearize_landmark(
                            estimator.lmdb.landmark(block.landmark_id),
                            &estimator.calib,
                            &self.relative_pose_lin,
                        );
                        all_valid &= !block.is_numerical_failure();
                    }
                    (sum, all_valid)
                })
                .reduce(|| (S::zero(), true), |(a, av), (b, bv)| (a + b, av && bv))
        } else {
            let mut sum = S::zero();
            let mut all_valid = true;
            for block in &mut self.landmark_blocks {
                sum += block.linearize_landmark(
                    estimator.lmdb.landmark(block.landmark_id),
                    &estimator.calib,
                    &self.relative_pose_lin,
                );
                all_valid &= !block.is_numerical_failure();
            }
            (sum, all_valid)
        };
        for block in &mut self.imu_blocks {
            error += block.linearize_imu(&estimator.frame_states);
        }
        if let Some(prior) = self.marginalization {
            error += estimator.compute_marg_prior_error(prior);
        }
        (error, valid)
    }
    fn perform_qr(&mut self) {
        let threads = rayon::current_num_threads();
        if threads >= 2 && self.landmark_blocks.len() >= 48 {
            let chunk = self.landmark_blocks.len().div_ceil(threads).max(1);
            self.landmark_blocks
                .par_chunks_mut(chunk)
                .for_each(|blocks| {
                    for block in blocks {
                        block.perform_qr();
                    }
                });
        } else {
            for block in &mut self.landmark_blocks {
                block.perform_qr();
            }
        }
    }
    /// # Panics
    /// Requires nonnegative damping.
    fn set_pose_damping(&mut self, lambda: S) {
        assert!(lambda >= S::zero());
        self.pose_damping = lambda;
        self.pose_damping_sqrt = lambda.sqrt();
    }
    fn has_pose_damping(&self) -> bool {
        self.pose_damping > S::zero()
    }
    /// # Panics
    /// Requires a pose increment matching the ordering.
    fn back_substitute(
        &mut self,
        estimator: &mut BundleAdjustmentBase<S>,
        increment: &DVector<S>,
    ) -> S {
        assert_eq!(increment.len(), self.order.total_size);
        let mut decrease = S::zero();
        for block in &mut self.landmark_blocks {
            block.back_substitute(
                estimator.lmdb.landmark_mut(block.landmark_id),
                increment,
                &mut decrease,
            );
        }
        for block in &self.imu_blocks {
            block.back_substitute(increment, &mut decrease);
        }
        if let Some(prior) = self.marginalization {
            decrease += estimator.compute_marg_prior_model_cost_change(
                prior,
                &self.marg_scaling,
                &increment.rows(0, prior.h.ncols()).into_owned(),
            );
        }
        decrease
    }
    fn back_substitute_with_normal_equations(
        &mut self,
        estimator: &mut BundleAdjustmentBase<S>,
        increment: &DVector<S>,
        h: &DMatrix<S>,
        b: &DVector<S>,
    ) -> S {
        if self.has_pose_damping()
            || !self.marg_scaling.is_empty()
            || self
                .landmark_blocks
                .iter()
                .any(LandmarkBlockAbsDynamic::has_landmark_damping)
        {
            return self.back_substitute(estimator, increment);
        }
        let mut r1_half_sq = S::zero();
        for block in &mut self.landmark_blocks {
            r1_half_sq += block.back_substitute_undamped(
                estimator.lmdb.landmark_mut(block.landmark_id),
                increment,
            );
        }
        let h_inc = h * increment;
        let half = S::from_f64_lossy(0.5);
        r1_half_sq - increment.dot(&(h_inc * half + b))
    }

    fn jacobian_column_squared_norms(&self) -> DVector<S> {
        let mut result = DVector::zeros(self.order.total_size);
        for block in &self.landmark_blocks {
            block.add_pose_diagonal_squared(&mut result);
        }
        for block in &self.imu_blocks {
            block.add_jp_diag2(&mut result);
        }
        if let Some(prior) = self.marginalization {
            for col in 0..prior.h.ncols() {
                let scaling = if self.marg_scaling.is_empty() {
                    S::one()
                } else {
                    self.marg_scaling[col]
                };
                result[col] += prior.h.column(col).map(|v| v * scaling).norm_squared();
            }
        }
        result
    }
    fn scale_jl_cols(&mut self) {
        for block in &mut self.landmark_blocks {
            block.scale_landmark_columns();
        }
    }
    /// # Panics
    /// Requires unscaled marginalization data and valid block states.
    fn scale_jp_cols(&mut self, scaling: &DVector<S>) {
        for block in &mut self.landmark_blocks {
            block.scale_pose_columns(scaling);
        }
        for block in &mut self.imu_blocks {
            block.scale_jp_cols(scaling);
        }
        if let Some(prior) = self.marginalization {
            assert!(self.marg_scaling.is_empty());
            self.marg_scaling = scaling.rows(0, prior.h.ncols()).into_owned();
        }
    }
    fn set_landmark_damping(&mut self, lambda: S) {
        for block in &mut self.landmark_blocks {
            block.set_landmark_damping(lambda);
        }
    }
    /// # Panics
    /// Requires a square-root marginalization prior and valid block dimensions.
    fn assemble_square_root_system(
        &self,
        estimator: &BundleAdjustmentBase<S>,
    ) -> (DMatrix<S>, DVector<S>) {
        let imu_start = self.num_rows;
        let damping_start = imu_start + self.imu_blocks.len() * 15;
        let marg_start = damping_start
            + if self.has_pose_damping() {
                self.order.total_size
            } else {
                0
            };
        let rows = marg_start + self.marginalization.map_or(0, |prior| prior.h.nrows());
        let mut jacobian = DMatrix::zeros(rows, self.order.total_size);
        let mut residual = DVector::zeros(rows);
        for (block, &offset) in self.landmark_blocks.iter().zip(&self.landmark_offsets) {
            block.write_reduced_system(&mut jacobian, &mut residual, offset);
        }
        for (index, block) in self.imu_blocks.iter().enumerate() {
            block.add_dense_q2jp_q2r(&mut jacobian, &mut residual, imu_start + index * 15);
        }
        if self.has_pose_damping() {
            for i in 0..self.num_cameras * POSE_SIZE {
                jacobian[(damping_start + i, i)] = self.pose_damping_sqrt;
            }
        }
        if let Some(prior) = self.marginalization {
            assert!(prior.is_sqrt);
            let delta = estimator.compute_delta(&prior.order);
            for col in 0..prior.h.ncols() {
                let scaling = if self.marg_scaling.is_empty() {
                    S::one()
                } else {
                    self.marg_scaling[col]
                };
                for row in 0..prior.h.nrows() {
                    jacobian[(marg_start + row, col)] = prior.h[(row, col)] * scaling;
                }
            }
            residual
                .rows_mut(marg_start, prior.h.nrows())
                .copy_from(&(&prior.h * delta + &prior.b));
        }
        (jacobian, residual)
    }
    /// # Panics
    /// Requires an unscaled marginalization prior.
    fn assemble_normal_equations(
        &self,
        estimator: &BundleAdjustmentBase<S>,
    ) -> (DMatrix<S>, DVector<S>) {
        let size = self.order.total_size;
        let threads = rayon::current_num_threads();
        let (mut hessian, rhs) = if threads >= 2 && self.landmark_blocks.len() >= 48 {
            let chunk_size = self.landmark_blocks.len().div_ceil(threads).max(1);
            self.landmark_blocks
                .par_chunks(chunk_size)
                .map(|blocks| {
                    let (mut h, mut b) = (DMatrix::zeros(size, size), DVector::zeros(size));
                    let mut scratch = GramScratch::default();
                    for block in blocks {
                        block.add_dense_h_b_lower_with_scratch(&mut h, &mut b, &mut scratch);
                    }
                    (h, b)
                })
                .reduce_with(|(h, b), (other_h, other_b)| (h + other_h, b + other_b))
                .unwrap_or_else(|| (DMatrix::zeros(size, size), DVector::zeros(size)))
        } else {
            let (mut h, mut b) = (DMatrix::zeros(size, size), DVector::zeros(size));
            let mut scratch = GramScratch::default();
            for block in &self.landmark_blocks {
                block.add_dense_h_b_lower_with_scratch(&mut h, &mut b, &mut scratch);
            }
            (h, b)
        };
        for col in 0..size {
            for row in col + 1..size {
                hessian[(col, row)] = hessian[(row, col)];
            }
        }
        let mut accumulator = DenseAccumulator::from_parts(hessian, rhs);
        for block in &self.imu_blocks {
            block.add_dense_h_b(&mut accumulator);
        }
        let (mut hessian, mut rhs) = accumulator.into_parts();
        if self.has_pose_damping() {
            for i in 0..size {
                hessian[(i, i)] += self.pose_damping;
            }
        }
        if let Some(prior) = self.marginalization {
            assert!(
                self.marg_scaling.is_empty(),
                "upstream prior H/b scaling is unsupported"
            );
            // The borrowed prior is fixed across outer iterations. Its RHS follows the state.
            let prior_h = if prior.is_sqrt {
                self.prior_normal
                    .get_or_init(|| prior.h.transpose() * &prior.h)
            } else {
                &prior.h
            };
            estimator.add_marg_prior(prior, prior_h, self.order, &mut hessian, &mut rhs);
        }
        (hessian, rhs)
    }

    fn update_chord_rhs(
        &mut self,
        estimator: &BundleAdjustmentBase<S>,
    ) -> Option<(S, DVector<S>, bool)> {
        if !self.marg_scaling.is_empty()
            || self.has_pose_damping()
            || !self
                .landmark_blocks
                .iter()
                .all(LandmarkBlockAbsDynamic::supports_chord)
        {
            return None;
        }
        for (&(host, target), relative) in self.frame_pairs.iter().zip(&mut self.relative_pose_lin)
        {
            if host == target {
                relative.t_t_h = Matrix4::identity();
            } else {
                let host_state = estimator.pose_linearization_at(host.frame_id);
                let target_state = estimator.pose_linearization_at(target.frame_id);
                let pose = compute_rel_pose(
                    host_state.pose(),
                    &estimator.calib.t_i_c[host.cam_id],
                    target_state.pose(),
                    &estimator.calib.t_i_c[target.cam_id],
                    None,
                    None,
                );
                relative.t_t_h = crate::utils::sophus_utils::se3_matrix(&pose);
            }
        }

        let size = self.order.total_size;
        let mut rhs = DVector::zeros(size);
        let mut error = S::zero();
        let mut all_valid = true;
        for block in &mut self.landmark_blocks {
            let (e, valid) = block.update_residual_and_rhs(
                estimator.lmdb.landmark(block.landmark_id),
                &estimator.calib,
                &self.relative_pose_lin,
                &mut rhs,
            );
            error += e;
            all_valid &= valid;
        }
        for block in &mut self.imu_blocks {
            error += block.linearize_imu(&estimator.frame_states);
            block.add_dense_b(&mut rhs);
        }
        if let Some(prior) = self.marginalization {
            error += estimator.compute_marg_prior_error(prior);
            estimator.add_marg_prior_rhs(prior, &mut rhs);
        }
        Some((error, rhs, all_valid))
    }
}
