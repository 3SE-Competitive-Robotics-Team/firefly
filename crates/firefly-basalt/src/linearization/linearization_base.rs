use super::{
    linearization_abs_qr::LinearizationAbsQr,
    linearization_sc::{LinearizationAbsSc, LinearizationRelSc},
};
use crate::utils::vio_config::LinearizationType;
use crate::{
    utils::imu_types::{AbsOrderMap, ImuLinData, MargLinData},
    vi_estimator::ba_base::BundleAdjustmentBase,
    vi_estimator::landmark_database::ObservationIndex,
};
use firefly_camera_models::scalar::BasaltScalar;
use nalgebra::{DMatrix, DVector};
use std::collections::{BTreeSet, HashSet};

#[derive(Clone, Copy, Debug)]
pub struct Options<S: BasaltScalar> {
    pub lb_options: super::landmark_block::Options<S>,
    pub linearization_type: LinearizationType,
}
#[must_use]
pub fn is_linearization_sqrt(kind: LinearizationType) -> bool {
    match kind {
        LinearizationType::AbsQr => true,
        LinearizationType::AbsSc | LinearizationType::RelSc => false,
    }
}

/// 三种线性化后端共用的接口：绝对 QR、绝对 Schur 补、相对 Schur 补。
///
/// 调用方只依赖本 trait，新增后端时签名只需实现一次。
pub trait Linearization<S: BasaltScalar, const POSE_SIZE: usize>: Send + Sync {
    fn linearize_problem(&mut self, estimator: &BundleAdjustmentBase<S>) -> (S, bool);
    fn perform_qr(&mut self);
    fn back_substitute(
        &mut self,
        estimator: &mut BundleAdjustmentBase<S>,
        increment: &DVector<S>,
    ) -> S;
    /// Fast back-substitution using pre-assembled undamped normal equations `(H, b)`
    /// to evaluate the exact quadratic model decrease in `O(n²)` instead of scanning `Q₂`.
    fn back_substitute_with_normal_equations(
        &mut self,
        estimator: &mut BundleAdjustmentBase<S>,
        increment: &DVector<S>,
        _h: &DMatrix<S>,
        _b: &DVector<S>,
    ) -> S {
        self.back_substitute(estimator, increment)
    }
    /// Assemble dense `(H, b)` normal equations, including damping and prior terms.
    #[must_use]
    fn assemble_normal_equations(
        &self,
        estimator: &BundleAdjustmentBase<S>,
    ) -> (DMatrix<S>, DVector<S>);
    /// Assemble a reduced `(J, r)` square-root system.
    /// Schur backends factor the assembled normal equations.
    #[must_use]
    fn assemble_square_root_system(
        &self,
        estimator: &BundleAdjustmentBase<S>,
    ) -> (DMatrix<S>, DVector<S>);
    fn set_pose_damping(&mut self, lambda: S);
    #[must_use]
    fn has_pose_damping(&self) -> bool;
    fn set_landmark_damping(&mut self, lambda: S);
    fn scale_jl_cols(&mut self);
    fn scale_jp_cols(&mut self, scaling: &DVector<S>);
    /// Compute squared state-Jacobian column norms for column scaling.
    /// # Panics
    /// Only the absolute QR backend implements column scaling; Schur backends abort this query.
    #[must_use]
    fn jacobian_column_squared_norms(&self) -> DVector<S>;
    /// Re-evaluate only the residual vector and assemble the updated RHS `b` reusing the
    /// existing linearized Jacobians and orthogonal QR factors (Chord Gauss-Newton step).
    fn update_chord_rhs(
        &mut self,
        _estimator: &BundleAdjustmentBase<S>,
    ) -> Option<(S, DVector<S>, bool)> {
        None
    }
}

/// 按配置选出的线性化后端。
///
/// # Panics
/// 后端构造要求调用方提供与配置一致的状态与航迹输入。
#[must_use]
#[expect(
    clippy::too_many_arguments,
    clippy::implicit_hasher,
    reason = "Original factory parameters; the lost set comes from the estimator"
)]
pub fn create<'a, S: BasaltScalar, const POSE_SIZE: usize>(
    estimator: &BundleAdjustmentBase<S>,
    order: &'a AbsOrderMap,
    options: Options<S>,
    marginalization: Option<&'a MargLinData<S>>,
    imu: Option<&'a ImuLinData<'a, S>>,
    used: Option<&'a BTreeSet<i64>>,
    lost: Option<&'a HashSet<usize>>,
    last_timestamp: i64,
) -> Box<dyn Linearization<S, POSE_SIZE> + 'a> {
    match options.linearization_type {
        LinearizationType::AbsQr => Box::new(LinearizationAbsQr::new(
            estimator,
            order,
            options,
            marginalization,
            imu,
            used,
            lost,
            last_timestamp,
        )),
        LinearizationType::AbsSc => Box::new(LinearizationAbsSc::<S, POSE_SIZE>::new(
            estimator,
            order,
            options,
            marginalization,
            imu,
            used,
            lost,
            last_timestamp,
        )),
        LinearizationType::RelSc => Box::new(LinearizationRelSc::<S, POSE_SIZE>::new(
            estimator,
            order,
            options,
            marginalization,
            imu,
            used,
            lost,
            last_timestamp,
        )),
    }
}

/// 参与本次线性化的观测。
///
/// 没有帧过滤需求时直接借用整张索引；只有边缘化与丢失地标才需要物化一份过滤结果。
pub(crate) enum SelectedObservations<'a> {
    All(&'a ObservationIndex),
    Filtered(ObservationIndex),
}

impl<'a> SelectedObservations<'a> {
    pub(crate) fn select(
        observations: &'a ObservationIndex,
        used: Option<&BTreeSet<i64>>,
        lost: Option<&HashSet<usize>>,
        last_timestamp: i64,
    ) -> Self {
        let Some(used) = used else {
            return Self::All(observations);
        };
        let mut selected = ObservationIndex::new();
        for (&host, targets) in observations {
            let include_host = used.contains(&host.frame_id);
            let mut target_map = std::collections::BTreeMap::new();
            for (&target, ids) in targets {
                if target.frame_id > last_timestamp {
                    continue;
                }
                if include_host {
                    target_map.insert(target, ids.clone());
                } else if let Some(lost) = lost {
                    let ids: BTreeSet<_> =
                        ids.iter().filter(|id| lost.contains(id)).copied().collect();
                    if !ids.is_empty() {
                        target_map.insert(target, ids);
                    }
                }
            }
            if !target_map.is_empty() {
                selected.insert(host, target_map);
            }
        }
        Self::Filtered(selected)
    }

    pub(crate) fn index(&self) -> &ObservationIndex {
        match self {
            Self::All(observations) => observations,
            Self::Filtered(observations) => observations,
        }
    }
}

pub(crate) fn normal_to_square_root<S: BasaltScalar>(
    hessian: nalgebra::DMatrix<S>,
    rhs: &nalgebra::DVector<S>,
) -> (nalgebra::DMatrix<S>, nalgebra::DVector<S>) {
    use nalgebra::DMatrix;
    let size = hessian.nrows();
    let ldlt = crate::utils::ldlt::Ldlt::new(hessian);
    let diagonal = ldlt
        .diagonal()
        .map(|v| if v < S::zero() { S::zero() } else { v }.sqrt());
    let mut root = DMatrix::identity(size, size);
    ldlt.permute_rows(&mut root);
    root = ldlt.lower().transpose() * root;
    for row in 0..size {
        root.row_mut(row).scale_mut(diagonal[row]);
    }
    let mut result = DMatrix::from_column_slice(size, 1, rhs.as_slice());
    ldlt.permute_rows(&mut result);
    ldlt.solve_lower(&mut result);
    for row in 0..size {
        result[(row, 0)] = if diagonal[row] > S::min_positive_value().sqrt() {
            result[(row, 0)] / diagonal[row]
        } else {
            S::zero()
        };
    }
    (root, result.column(0).into_owned())
}

#[cfg(test)]
mod tests {
    use super::{ObservationIndex, SelectedObservations};
    use firefly_camera_models::observation::TimeCamId;
    use std::collections::{BTreeMap, BTreeSet, HashSet};

    #[test]
    fn schur_observations_keep_used_hosts_and_lost_landmarks_through_cutoff() {
        let used_host = TimeCamId::new(10, 0);
        let other_host = TimeCamId::new(10, 1);
        let outside_host = TimeCamId::new(20, 0);
        let cutoff = TimeCamId::new(30, 1);
        let future = TimeCamId::new(31, 0);
        let observations = ObservationIndex::from([
            (
                used_host,
                BTreeMap::from([(cutoff, BTreeSet::from([1])), (future, BTreeSet::from([1]))]),
            ),
            (other_host, BTreeMap::from([(cutoff, BTreeSet::from([2]))])),
            (
                outside_host,
                BTreeMap::from([
                    (used_host, BTreeSet::from([4])),
                    (cutoff, BTreeSet::from([3, 4])),
                    (future, BTreeSet::from([3])),
                ]),
            ),
        ]);
        let lost = HashSet::from([3]);
        let all = SelectedObservations::select(&observations, None, Some(&lost), 0);
        assert_eq!(
            std::ptr::from_ref(all.index()),
            std::ptr::from_ref(&observations)
        );

        let used = BTreeSet::from([10]);
        let selected = SelectedObservations::select(&observations, Some(&used), Some(&lost), 30);
        let mut expected = ObservationIndex::from([
            (used_host, BTreeMap::from([(cutoff, BTreeSet::from([1]))])),
            (other_host, BTreeMap::from([(cutoff, BTreeSet::from([2]))])),
            (
                outside_host,
                BTreeMap::from([(cutoff, BTreeSet::from([3]))]),
            ),
        ]);
        assert_eq!(selected.index(), &expected);

        expected.remove(&outside_host);
        let selected = SelectedObservations::select(&observations, Some(&used), None, 30);
        assert_eq!(selected.index(), &expected);
    }
}
