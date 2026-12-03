//! 绝对位姿与相对位姿两种 Schur 补后端。
//!
//! 两者的差异只有三处：线性化产物的数据类型、点更新、以及往累加器里装配的方式；
//! 其余流程（IMU 块、阻尼、先验、回代）完全相同，因此共用一份实现。

use super::{
    imu_block::ImuBlock,
    linearization_base::{Linearization, Options, SelectedObservations, normal_to_square_root},
};
use crate::{
    optimization::accumulator::DenseAccumulator,
    utils::imu_types::{AbsOrderMap, ImuLinData, MargLinData},
    vi_estimator::{
        ba_base::BundleAdjustmentBase,
        landmark_database::{LandmarkDatabase, ObservationIndex},
        sc_ba_base::{self, AbsLinData, RelLinData},
    },
};
use firefly_camera_models::scalar::BasaltScalar;
use nalgebra::{DMatrix, DVector};
use rayon::prelude::*;
use std::collections::{BTreeSet, HashSet};
use std::marker::PhantomData;

/// 线性化所在的空间：绝对位姿或相对位姿。
pub(crate) trait ScSpace<S: BasaltScalar>: Send + Sync {
    type Data: Send + Sync;
    fn linearize(
        observations: &ObservationIndex,
        estimator: &BundleAdjustmentBase<S>,
    ) -> (Vec<Self::Data>, S);
    fn update_points(
        order: &AbsOrderMap,
        data: &Self::Data,
        increment: &DVector<S>,
        landmarks: &mut LandmarkDatabase<S>,
        decrease: Option<&mut S>,
    );
    fn accumulate(data: &Self::Data, order: &AbsOrderMap, accumulator: &mut DenseAccumulator<S>);
}

/// 直接在绝对位姿上线性化。
pub(crate) struct AbsSpace;
impl<S: BasaltScalar> ScSpace<S> for AbsSpace {
    type Data = AbsLinData<S>;
    fn linearize(
        observations: &ObservationIndex,
        estimator: &BundleAdjustmentBase<S>,
    ) -> (Vec<Self::Data>, S) {
        sc_ba_base::linearize_helper_abs(observations, estimator)
    }
    fn update_points(
        order: &AbsOrderMap,
        data: &Self::Data,
        increment: &DVector<S>,
        landmarks: &mut LandmarkDatabase<S>,
        decrease: Option<&mut S>,
    ) {
        sc_ba_base::update_points_abs(order, data, increment, landmarks, decrease);
    }
    fn accumulate(data: &Self::Data, order: &AbsOrderMap, accumulator: &mut DenseAccumulator<S>) {
        sc_ba_base::linearize_abs(data, order, accumulator);
    }
}

/// 先在相对位姿上线性化，再换算回绝对位姿。
pub(crate) struct RelSpace;
impl<S: BasaltScalar> ScSpace<S> for RelSpace {
    type Data = RelLinData<S>;
    fn linearize(
        observations: &ObservationIndex,
        estimator: &BundleAdjustmentBase<S>,
    ) -> (Vec<Self::Data>, S) {
        sc_ba_base::linearize_helper(observations, estimator)
    }
    fn update_points(
        order: &AbsOrderMap,
        data: &Self::Data,
        increment: &DVector<S>,
        landmarks: &mut LandmarkDatabase<S>,
        decrease: Option<&mut S>,
    ) {
        sc_ba_base::update_points(order, data, increment, landmarks, decrease);
    }
    fn accumulate(data: &Self::Data, order: &AbsOrderMap, accumulator: &mut DenseAccumulator<S>) {
        let (hessian, rhs) = sc_ba_base::linearize_rel(data);
        sc_ba_base::linearize_rel_to_abs(&hessian, &rhs, &data.base, order, accumulator);
    }
}

/// 绝对位姿 Schur 补后端。
pub(crate) type LinearizationAbsSc<'a, S, const POSE_SIZE: usize> =
    LinearizationSc<'a, S, AbsSpace, POSE_SIZE>;
/// 相对位姿 Schur 补后端。
pub(crate) type LinearizationRelSc<'a, S, const POSE_SIZE: usize> =
    LinearizationSc<'a, S, RelSpace, POSE_SIZE>;

pub(crate) struct LinearizationSc<'a, S: BasaltScalar, Space: ScSpace<S>, const POSE_SIZE: usize> {
    data: Vec<Space::Data>,
    imu_blocks: Vec<ImuBlock<'a, S>>,
    order: &'a AbsOrderMap,
    marginalization: Option<&'a MargLinData<S>>,
    used: Option<&'a BTreeSet<i64>>,
    lost: Option<&'a HashSet<usize>>,
    last_timestamp: i64,
    pose_damping: S,
    space: PhantomData<Space>,
}

impl<'a, S: BasaltScalar, Space: ScSpace<S>, const POSE_SIZE: usize>
    LinearizationSc<'a, S, Space, POSE_SIZE>
{
    #[must_use]
    #[expect(clippy::too_many_arguments, reason = "Original factory inputs")]
    /// # Panics
    /// Requires six-dimensional poses and matching robust-loss settings.
    pub fn new(
        estimator: &BundleAdjustmentBase<S>,
        order: &'a AbsOrderMap,
        options: Options<S>,
        marginalization: Option<&'a MargLinData<S>>,
        imu: Option<&'a ImuLinData<'a, S>>,
        used: Option<&'a BTreeSet<i64>>,
        lost: Option<&'a HashSet<usize>>,
        last_timestamp: i64,
    ) -> Self {
        assert_eq!(POSE_SIZE, 6);
        assert_eq!(options.lb_options.huber_parameter, estimator.huber_thresh);
        assert_eq!(options.lb_options.obs_std_dev, estimator.obs_std_dev);
        Self {
            data: Vec::new(),
            imu_blocks: imu.map_or_else(Vec::new, |data| {
                data.imu_meas
                    .values()
                    .map(|measurement| ImuBlock::new(measurement, data, order))
                    .collect()
            }),
            order,
            marginalization,
            used,
            lost,
            last_timestamp,
            pose_damping: S::zero(),
            space: PhantomData,
        }
    }
}

impl<S: BasaltScalar, Space: ScSpace<S>, const POSE_SIZE: usize> Linearization<S, POSE_SIZE>
    for LinearizationSc<'_, S, Space, POSE_SIZE>
{
    fn linearize_problem(&mut self, estimator: &BundleAdjustmentBase<S>) -> (S, bool) {
        self.pose_damping = S::zero();
        let selection = SelectedObservations::select(
            estimator.lmdb.observations(),
            self.used,
            self.lost,
            self.last_timestamp,
        );
        let (data, mut error) = Space::linearize(selection.index(), estimator);
        self.data = data;
        for block in &mut self.imu_blocks {
            error += block.linearize_imu(&estimator.frame_states);
        }
        if let Some(prior) = self.marginalization {
            error += estimator.compute_marg_prior_error(prior);
        }
        (error, true)
    }
    /// The original Schur path has no QR stage.
    fn perform_qr(&mut self) {}
    fn set_pose_damping(&mut self, lambda: S) {
        assert!(lambda >= S::zero());
        self.pose_damping = lambda;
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
        let negated = -increment;
        for data in &self.data {
            Space::update_points(
                self.order,
                data,
                &negated,
                &mut estimator.lmdb,
                Some(&mut decrease),
            );
        }
        for block in &self.imu_blocks {
            block.back_substitute(increment, &mut decrease);
        }
        if let Some(prior) = self.marginalization {
            decrease += estimator.compute_marg_prior_model_cost_change(
                prior,
                &DVector::zeros(0),
                &increment.rows(0, prior.h.ncols()).into_owned(),
            );
        }
        decrease
    }
    fn assemble_normal_equations(
        &self,
        estimator: &BundleAdjustmentBase<S>,
    ) -> (DMatrix<S>, DVector<S>) {
        let create = || {
            let mut accumulator = DenseAccumulator::default();
            accumulator.reset(self.order.total_size);
            accumulator
        };
        let mut accumulator = self
            .data
            .par_iter()
            .fold(create, |mut accumulator, data| {
                Space::accumulate(data, self.order, &mut accumulator);
                accumulator
            })
            .reduce(create, |mut a, b| {
                a.join(&b);
                a
            });
        for block in &self.imu_blocks {
            block.add_dense_h_b(&mut accumulator);
        }
        let mut hessian = accumulator.h().clone();
        let mut rhs = accumulator.b().clone();
        if self.has_pose_damping() {
            for i in 0..hessian.nrows() {
                hessian[(i, i)] += self.pose_damping;
            }
        }
        if let Some(prior) = self.marginalization {
            estimator.linearize_marg_prior(prior, self.order, &mut hessian, &mut rhs);
        }
        (hessian, rhs)
    }
    fn assemble_square_root_system(
        &self,
        estimator: &BundleAdjustmentBase<S>,
    ) -> (DMatrix<S>, DVector<S>) {
        let (hessian, rhs) = self.assemble_normal_equations(estimator);
        normal_to_square_root(hessian, &rhs)
    }
    /// # Panics
    /// Always panics.
    fn jacobian_column_squared_norms(&self) -> DVector<S> {
        panic!("Schur complement does not implement Jacobian scaling")
    }
    /// # Panics
    /// Always panics.
    fn scale_jl_cols(&mut self) {
        panic!("Schur complement does not implement landmark scaling")
    }
    /// # Panics
    /// Always panics.
    fn scale_jp_cols(&mut self, _scaling: &DVector<S>) {
        panic!("Schur complement does not implement pose scaling")
    }
    /// # Panics
    /// Always panics.
    fn set_landmark_damping(&mut self, _lambda: S) {
        panic!("Schur complement does not implement landmark damping")
    }
}
