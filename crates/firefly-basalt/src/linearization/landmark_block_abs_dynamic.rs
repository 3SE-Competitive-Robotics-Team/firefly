use super::landmark_block::{Options, RelPoseLin, State};
use crate::{
    utils::{ba_utils::linearize_point_precomputed, imu_types::AbsOrderMap},
    vi_estimator::landmark_database::Keypoint,
};
use firefly_camera_models::calibration::Calibration;
use firefly_camera_models::camera::stereographic_param::StereographicParam;
use firefly_camera_models::observation::TimeCamId;
use firefly_camera_models::scalar::BasaltScalar;
use nalgebra::{DMatrix, DVector, SMatrix, Vector2, Vector3};
use std::any::Any;
use std::collections::HashMap;

const STACK_COLS: usize = 64;
const STACK_ROWS: usize = 64;

/// Reusable per-worker scratch buffers for compact Gram accumulation (`Q₂ᵀ J_p` → `H`, `b`).
pub(crate) struct GramScratch<S> {
    h: Vec<S>,
    b: Vec<S>,
}

impl<S> Default for GramScratch<S> {
    fn default() -> Self {
        Self {
            h: Vec::new(),
            b: Vec::new(),
        }
    }
}

fn faer_syrk_and_gemv<
    T: faer::traits::RealField + Copy + core::ops::AddAssign + core::ops::Mul<Output = T>,
>(
    storage: &[T],
    rows: usize,
    ncols: usize,
    p: usize,
    res_col: usize,
    h_buf: &mut [T],
    b_buf: &mut [T],
) {
    use faer::{Accum, MatMut, MatRef, Par};

    let full = MatRef::from_row_major_slice(storage, rows, ncols);
    let a = full.subcols(0, p);
    let local_h = MatMut::from_column_major_slice_mut(h_buf, p, p);
    faer::linalg::matmul::matmul(
        local_h,
        Accum::Replace,
        a.transpose(),
        a,
        T::one_impl(),
        Par::Seq,
    );
    b_buf.fill(T::zero_impl());
    for row in 0..rows {
        let base = row * ncols;
        let r_val = storage[base + res_col];
        let j_row = &storage[base..base + p];
        for (dst, &jv) in b_buf.iter_mut().zip(j_row) {
            *dst += jv * r_val;
        }
    }
}

/// Multiplies a 2×6 reprojection Jacobian by a block-upper-triangular 6×6 relative-pose
/// Jacobian (`bottom-left 3×3 == 0`) and accumulates into two storage rows.
#[inline]
fn add_mul_block_upper_2x6<S: BasaltScalar>(
    dst0: &mut [S],
    dst1: &mut [S],
    a: &SMatrix<S, 2, 6>,
    b: &SMatrix<S, 6, 6>,
) {
    let a00 = a[(0, 0)];
    let a01 = a[(0, 1)];
    let a02 = a[(0, 2)];
    let a03 = a[(0, 3)];
    let a04 = a[(0, 4)];
    let a05 = a[(0, 5)];
    let a10 = a[(1, 0)];
    let a11 = a[(1, 1)];
    let a12 = a[(1, 2)];
    let a13 = a[(1, 3)];
    let a14 = a[(1, 4)];
    let a15 = a[(1, 5)];
    for c in 0..3 {
        let b0 = b[(0, c)];
        let b1 = b[(1, c)];
        let b2 = b[(2, c)];
        dst0[c] += a00 * b0 + a01 * b1 + a02 * b2;
        dst1[c] += a10 * b0 + a11 * b1 + a12 * b2;
    }
    for c in 3..6 {
        let b0 = b[(0, c)];
        let b1 = b[(1, c)];
        let b2 = b[(2, c)];
        let b3 = b[(3, c)];
        let b4 = b[(4, c)];
        let b5 = b[(5, c)];
        dst0[c] += a00 * b0 + a01 * b1 + a02 * b2 + a03 * b3 + a04 * b4 + a05 * b5;
        dst1[c] += a10 * b0 + a11 * b1 + a12 * b2 + a13 * b3 + a14 * b4 + a15 * b5;
    }
}

fn householder_apply_4rows<T: BasaltScalar>(
    storage: &mut [T],
    ncols: usize,
    column: usize,
    essential: &[T],
    tau: T,
    dot: &mut [T],
) {
    let tail_len = essential.len();
    dot.fill(T::zero());

    let mut r = 0;
    while r + 4 <= tail_len {
        let e0 = essential[r];
        let e1 = essential[r + 1];
        let e2 = essential[r + 2];
        let e3 = essential[r + 3];
        let base = (column + 1 + r) * ncols;
        let r0 = &storage[base..base + ncols];
        let r1 = &storage[base + ncols..base + 2 * ncols];
        let r2 = &storage[base + 2 * ncols..base + 3 * ncols];
        let r3 = &storage[base + 3 * ncols..base + 4 * ncols];
        for c in 0..ncols {
            let mut acc = dot[c];
            acc += e0 * r0[c];
            acc += e1 * r1[c];
            acc += e2 * r2[c];
            acc += e3 * r3[c];
            dot[c] = acc;
        }
        r += 4;
    }
    while r < tail_len {
        let e0 = essential[r];
        let row_slice = &storage[(column + 1 + r) * ncols..(column + 2 + r) * ncols];
        for (d, &v) in dot.iter_mut().zip(row_slice) {
            *d += e0 * v;
        }
        r += 1;
    }

    let pivot_row = &mut storage[column * ncols..(column + 1) * ncols];
    for (v, d) in pivot_row.iter_mut().zip(dot.iter_mut()) {
        *d += *v;
        *v -= tau * *d;
    }

    let mut r = 0;
    while r + 4 <= tail_len {
        let te0 = tau * essential[r];
        let te1 = tau * essential[r + 1];
        let te2 = tau * essential[r + 2];
        let te3 = tau * essential[r + 3];
        let base = (column + 1 + r) * ncols;
        let (s0, rest) = storage[base..base + 4 * ncols].split_at_mut(ncols);
        let (s1, rest) = rest.split_at_mut(ncols);
        let (s2, s3) = rest.split_at_mut(ncols);
        for c in 0..ncols {
            let d = dot[c];
            s0[c] -= te0 * d;
            s1[c] -= te1 * d;
            s2[c] -= te2 * d;
            s3[c] -= te3 * d;
        }
        r += 4;
    }
    while r < tail_len {
        let te0 = tau * essential[r];
        let row_slice = &mut storage[(column + 1 + r) * ncols..(column + 2 + r) * ncols];
        for (v, &d) in row_slice.iter_mut().zip(dot.iter()) {
            *v -= te0 * d;
        }
        r += 1;
    }
}

#[derive(Clone, Debug)]
struct Observation<S: BasaltScalar> {
    pixel: Vector2<S>,
    cam_id: usize,
    host_local_col: usize,
    target_local_col: Option<usize>,
    same_host_target: bool,
    pair_index: usize,
}

#[derive(Clone, Debug)]
pub struct LandmarkBlockAbsDynamic<S: BasaltScalar, const POSE_SIZE: usize> {
    pub landmark_id: usize,
    host: TimeCamId,
    options: Options<S>,
    state: State,
    /// Compact **row-major** storage of shape `(nrows, ncols)`:
    /// - columns `0..landmark_col`: the observed pose blocks (`POSE_SIZE` each)
    /// - columns `landmark_col..landmark_col + 3`: landmark Jacobian `J_l`
    /// - column `residual_col`: residual `r`
    ///
    /// Row-major layout keeps all `ncols` entries of each row contiguous, enabling
    /// auto-vectorized NEON SIMD across columns in Householder QR, Givens rotations,
    /// pose scaling, and outer-product Gram accumulation.
    storage: Vec<S>,
    nrows: usize,
    ncols: usize,
    landmark_col: usize,
    residual_col: usize,
    landmark_scaling: Vector3<S>,
    damping_rotations: Vec<(S, S)>,
    /// Saved Householder reflectors from `perform_qr` for Chord residual-only updates.
    q_tau: [S; 3],
    q_ess: Vec<S>,
    observations: Vec<Observation<S>>,
    /// Sorted unique global pose column offsets for the compact 6-column pose blocks.
    pose_offsets: Vec<usize>,
    /// Expanded global column index for each compact pose column `0..landmark_col`.
    global_pose_cols: Vec<usize>,
    padding_index: usize,
    landmark_index: usize,
    residual_index: usize,
}

impl<S: BasaltScalar, const POSE_SIZE: usize> LandmarkBlockAbsDynamic<S, POSE_SIZE> {
    /// Allocate the compact row-major dense block covering only the observed pose blocks.
    /// # Panics
    /// Requires a host in the ordering, every relative pose, and pose size six.
    #[must_use]
    pub fn new(
        landmark_id: usize,
        point: &Keypoint<S>,
        pair_indices: &HashMap<(TimeCamId, TimeCamId), usize>,
        ordering: &AbsOrderMap,
        options: Options<S>,
    ) -> Self {
        assert_eq!(POSE_SIZE, 6);
        let host_offset = usize::try_from(ordering.abs_order_map[&point.host_kf_id.frame_id].0)
            .expect("nonnegative ordering");

        let obs_count = point.obs.len();
        let mut pose_offsets = Vec::with_capacity(obs_count + 1);
        pose_offsets.push(host_offset);
        for &target in point.obs.keys() {
            if let Some(entry) = ordering.abs_order_map.get(&target.frame_id) {
                pose_offsets.push(usize::try_from(entry.0).expect("nonnegative ordering"));
            }
        }
        pose_offsets.sort_unstable();
        pose_offsets.dedup();

        let host_local_col = pose_offsets
            .binary_search(&host_offset)
            .expect("host offset inserted")
            * POSE_SIZE;

        let mut observations = Vec::with_capacity(obs_count);
        for (&target, &pixel) in &point.obs {
            let target_local_col = ordering.abs_order_map.get(&target.frame_id).map(|entry| {
                let offset = usize::try_from(entry.0).expect("nonnegative ordering");
                pose_offsets
                    .binary_search(&offset)
                    .expect("target offset inserted")
                    * POSE_SIZE
            });
            observations.push(Observation {
                pixel,
                cam_id: target.cam_id,
                host_local_col,
                target_local_col,
                same_host_target: point.host_kf_id == target,
                pair_index: pair_indices[&(point.host_kf_id, target)],
            });
        }

        let mut global_pose_cols = Vec::with_capacity(pose_offsets.len() * POSE_SIZE);
        for &offset in &pose_offsets {
            global_pose_cols.extend(offset..offset + POSE_SIZE);
        }

        let padding_index = ordering.total_size;
        let landmark_index = padding_index + (4 - padding_index % 4) % 4;
        let residual_index = landmark_index + 3;

        let nrows = obs_count * 2 + 3;
        let landmark_col = global_pose_cols.len();
        let residual_col = landmark_col + 3;
        let ncols = residual_col + 1;
        let storage = vec![S::zero(); nrows * ncols];

        Self {
            landmark_id,
            host: point.host_kf_id,
            options,
            state: State::Allocated,
            storage,
            nrows,
            ncols,
            landmark_col,
            residual_col,
            landmark_scaling: Vector3::repeat(S::one()),
            damping_rotations: Vec::with_capacity(6),
            q_tau: [S::zero(); 3],
            q_ess: Vec::new(),
            observations,
            pose_offsets,
            global_pose_cols,
            padding_index,
            landmark_index,
            residual_index,
        }
    }

    #[must_use]
    pub fn state(&self) -> State {
        self.state
    }

    #[must_use]
    pub fn is_numerical_failure(&self) -> bool {
        self.state == State::NumericalFailure
    }

    #[must_use]
    pub fn host_keyframe(&self) -> TimeCamId {
        self.host
    }

    #[must_use]
    pub fn num_q2_rows(&self) -> usize {
        self.nrows - 3
    }

    /// Expand the compact storage into the full padded dense layout for diagnostics and tests.
    #[must_use]
    pub fn storage(&self) -> DMatrix<S> {
        let mut full = DMatrix::zeros(self.nrows, self.residual_index + 1);
        let ncols = self.ncols;
        for row in 0..self.nrows {
            let row_slice = &self.storage[row * ncols..(row + 1) * ncols];
            for (local_col, &global_col) in self.global_pose_cols.iter().enumerate() {
                full[(row, global_col)] = row_slice[local_col];
            }
            for c in 0..3 {
                full[(row, self.landmark_index + c)] = row_slice[self.landmark_col + c];
            }
            full[(row, self.residual_index)] = row_slice[self.residual_col];
        }
        full
    }

    #[must_use]
    pub fn has_landmark_damping(&self) -> bool {
        !self.damping_rotations.is_empty()
    }

    /// # Panics
    /// Requires the landmark layout and frame-pair indexing used at allocation.
    pub fn linearize_landmark(
        &mut self,
        point: &Keypoint<S>,
        calibration: &Calibration<S>,
        relative_poses: &[RelPoseLin<S>],
    ) -> S {
        assert_ne!(self.state, State::Uninitialized);
        assert_eq!(point.host_kf_id, self.host);
        assert_eq!(point.obs.len(), self.observations.len());

        self.storage.fill(S::zero());
        self.damping_rotations.clear();

        let mut unprojection_jacobian = SMatrix::<S, 4, 2>::zeros();
        let mut host_ray =
            StereographicParam::unproject(&point.direction, Some(&mut unprojection_jacobian));
        host_ray[3] = point.inv_dist;

        let ncols = self.ncols;
        let landmark_col = self.landmark_col;
        let residual_col = self.residual_col;
        let huber = self.options.huber_parameter;
        let huber_sq = huber * huber;
        let obs_std_dev = self.options.obs_std_dev;
        let obs_var = obs_std_dev * obs_std_dev;
        let half = S::from_f64_lossy(0.5);
        let two = S::from_f64_lossy(2.0);
        let nan = S::from_f64_lossy(f64::NAN);

        let mut numerically_valid = true;
        let mut error_sum = S::zero();

        for (index, observation) in self.observations.iter().enumerate() {
            let Some(target_local_col) = observation.target_local_col else {
                continue;
            };
            let relative = &relative_poses[observation.pair_index];
            let mut residual = Vector2::zeros();
            let mut pose_derivative = SMatrix::<S, 2, 6>::repeat(nan);
            let mut point_derivative = SMatrix::<S, 2, 3>::repeat(nan);
            let valid = linearize_point_precomputed(
                &observation.pixel,
                &host_ray,
                &unprojection_jacobian,
                &relative.t_t_h,
                &calibration.intrinsics[observation.cam_id],
                &mut residual,
                Some(&mut pose_derivative),
                Some(&mut point_derivative),
                None,
            );
            if self.options.use_valid_projections_only && !valid {
                continue;
            }
            numerically_valid &= pose_derivative
                .iter()
                .chain(point_derivative.iter())
                .all(nalgebra::ComplexField::is_finite);
            let squared = residual.norm_squared();
            let weight = if huber > S::zero() && squared > huber_sq {
                huber / squared.sqrt()
            } else {
                S::one()
            };
            let error = if huber > S::zero() {
                half * (two - weight) * weight * squared
            } else {
                half * squared
            };
            let sqrt_weight = weight.sqrt() / obs_std_dev;
            error_sum += error / obs_var;

            let row0_base = (index * 2) * ncols;
            let row1_base = row0_base + ncols;

            for c in 0..3 {
                self.storage[row0_base + landmark_col + c] = point_derivative[(0, c)] * sqrt_weight;
                self.storage[row1_base + landmark_col + c] = point_derivative[(1, c)] * sqrt_weight;
            }
            self.storage[row0_base + residual_col] = residual[0] * sqrt_weight;
            self.storage[row1_base + residual_col] = residual[1] * sqrt_weight;

            if !observation.same_host_target {
                pose_derivative *= sqrt_weight;
                let h_col = observation.host_local_col;
                let (row0, row1) = self.storage[row0_base..row1_base + ncols].split_at_mut(ncols);
                add_mul_block_upper_2x6(
                    &mut row0[h_col..h_col + 6],
                    &mut row1[h_col..h_col + 6],
                    &pose_derivative,
                    &relative.d_rel_d_h,
                );
                add_mul_block_upper_2x6(
                    &mut row0[target_local_col..target_local_col + 6],
                    &mut row1[target_local_col..target_local_col + 6],
                    &pose_derivative,
                    &relative.d_rel_d_t,
                );
            }
        }
        self.state = if numerically_valid {
            State::Linearized
        } else {
            State::NumericalFailure
        };
        error_sum
    }

    /// # Panics
    /// Requires a successfully linearized block with at least two observations.
    pub fn perform_qr(&mut self) {
        assert_eq!(self.state, State::Linearized);
        let rows = self.num_q2_rows();
        assert!(rows >= 3);
        let ncols = self.ncols;

        if self.options.use_householder {
            let mut stack_essential = [S::zero(); STACK_ROWS];
            let mut heap_essential = Vec::new();
            let mut stack_dot = [S::zero(); STACK_COLS];
            let mut heap_dot = Vec::new();
            self.q_ess.clear();

            for column in 0..3 {
                let remaining = rows - column;
                let tail_len = remaining - 1;
                let lcol = self.landmark_col + column;

                let essential: &mut [S] = if tail_len <= STACK_ROWS {
                    &mut stack_essential[..tail_len]
                } else {
                    heap_essential.resize(tail_len, S::zero());
                    &mut heap_essential[..tail_len]
                };

                let first = self.storage[column * ncols + lcol];
                let mut tail_squared = S::zero();
                for r in 0..tail_len {
                    let v = self.storage[(column + 1 + r) * ncols + lcol];
                    essential[r] = v;
                    tail_squared += v * v;
                }
                let tau = if tail_squared <= S::min_positive_value() {
                    essential.fill(S::zero());
                    S::zero()
                } else {
                    let mut beta = (first * first + tail_squared).sqrt();
                    if first >= S::zero() {
                        beta = -beta;
                    }
                    let denom = first - beta;
                    for e in essential.iter_mut() {
                        *e /= denom;
                    }
                    (beta - first) / beta
                };
                self.q_tau[column] = tau;
                self.q_ess.extend_from_slice(essential);

                if tail_len == 0 {
                    let factor = S::one() - tau;
                    for v in &mut self.storage[column * ncols..(column + 1) * ncols] {
                        *v *= factor;
                    }
                } else if tau != S::zero() {
                    let dot: &mut [S] = if ncols <= STACK_COLS {
                        &mut stack_dot[..ncols]
                    } else {
                        heap_dot.resize(ncols, S::zero());
                        &mut heap_dot[..ncols]
                    };
                    householder_apply_4rows(&mut self.storage, ncols, column, essential, tau, dot);
                }
            }
        } else {
            for column in 0..3 {
                let lcol = self.landmark_col + column;
                for row in (column + 1..rows).rev() {
                    let rotation = givens(
                        self.storage[(row - 1) * ncols + lcol],
                        self.storage[row * ncols + lcol],
                    );
                    rotate_row_major(&mut self.storage, ncols, row, row - 1, rotation);
                }
            }
        }
        self.state = State::Marginalized;
    }

    /// # Panics
    /// Requires a marginalized block and nonnegative damping.
    pub fn set_landmark_damping(&mut self, lambda: S) {
        assert_eq!(self.state, State::Marginalized);
        assert!(lambda >= S::zero());
        let start = self.num_q2_rows();
        let ncols = self.ncols;
        if self.has_landmark_damping() {
            assert_eq!(self.damping_rotations.len(), 6);
            for n in (0..3).rev() {
                for m in (0..=n).rev() {
                    let (c, s) = self.damping_rotations.pop().expect("six damping rotations");
                    rotate_row_major(&mut self.storage, ncols, start + n - m, n, (c, -s));
                }
            }
        }
        if lambda == S::zero() {
            for i in 0..3 {
                self.storage[(start + i) * ncols + self.landmark_col + i] = S::zero();
            }
        } else {
            assert!(
                self.landmark_scaling
                    .iter()
                    .all(nalgebra::ComplexField::is_finite)
            );
            let sqrt_lambda = lambda.sqrt();
            for i in 0..3 {
                self.storage[(start + i) * ncols + self.landmark_col + i] = sqrt_lambda;
            }
            for n in 0..3 {
                let lcol = self.landmark_col + n;
                for m in 0..=n {
                    let rotation = givens(
                        self.storage[n * ncols + lcol],
                        self.storage[(start + n - m) * ncols + lcol],
                    );
                    self.damping_rotations.push(rotation);
                    rotate_row_major(&mut self.storage, ncols, start + n - m, n, rotation);
                }
            }
        }
    }

    /// # Panics
    /// Requires a linearized block.
    pub fn scale_landmark_columns(&mut self) {
        assert_eq!(self.state, State::Linearized);
        let rows = self.num_q2_rows();
        let ncols = self.ncols;
        let lcol = self.landmark_col;
        let mut sq = [S::zero(); 3];
        for r in 0..rows {
            let base = r * ncols + lcol;
            let v0 = self.storage[base];
            let v1 = self.storage[base + 1];
            let v2 = self.storage[base + 2];
            sq[0] += v0 * v0;
            sq[1] += v1 * v1;
            sq[2] += v2 * v2;
        }
        for c in 0..3 {
            self.landmark_scaling[c] = S::one() / (self.options.jacobi_scaling_eps + sq[c].sqrt());
        }
        let s0 = self.landmark_scaling[0];
        let s1 = self.landmark_scaling[1];
        let s2 = self.landmark_scaling[2];
        for r in 0..rows {
            let base = r * ncols + lcol;
            self.storage[base] *= s0;
            self.storage[base + 1] *= s1;
            self.storage[base + 2] *= s2;
        }
    }

    /// # Panics
    /// Requires a marginalized, undamped block and the full pose scaling vector.
    pub fn scale_pose_columns(&mut self, scaling: &DVector<S>) {
        assert_eq!(self.state, State::Marginalized);
        assert!(!self.has_landmark_damping());
        assert_eq!(scaling.len(), self.padding_index);
        let rows = self.num_q2_rows();
        let ncols = self.ncols;
        let p = self.landmark_col;
        let mut stack_scale = [S::zero(); STACK_COLS];
        let mut heap_scale = Vec::new();
        let local_scale: &mut [S] = if p <= STACK_COLS {
            &mut stack_scale[..p]
        } else {
            heap_scale.resize(p, S::zero());
            &mut heap_scale[..p]
        };
        let scale_slice = scaling.as_slice();
        for (dst, &g) in local_scale.iter_mut().zip(&self.global_pose_cols) {
            *dst = scale_slice[g];
        }
        for r in 0..rows {
            let row_slice = &mut self.storage[r * ncols..r * ncols + p];
            for (v, &s) in row_slice.iter_mut().zip(local_scale.iter()) {
                *v *= s;
            }
        }
    }

    /// # Panics
    /// Requires a linearized block and a full pose-sized output.
    pub fn add_pose_diagonal_squared(&self, output: &mut DVector<S>) {
        assert_eq!(self.state, State::Linearized);
        assert!(
            self.observations
                .iter()
                .all(|observation| observation.target_local_col.is_some()),
            "upstream ordering lookup requires every observed target"
        );
        assert_eq!(output.len(), self.padding_index);
        let rows = self.num_q2_rows();
        let ncols = self.ncols;
        let p = self.landmark_col;
        let mut stack_acc = [S::zero(); STACK_COLS];
        let mut heap_acc = Vec::new();
        let acc: &mut [S] = if p <= STACK_COLS {
            &mut stack_acc[..p]
        } else {
            heap_acc.resize(p, S::zero());
            &mut heap_acc[..p]
        };
        acc.fill(S::zero());
        for r in 0..rows {
            let row_slice = &self.storage[r * ncols..r * ncols + p];
            for (dst, &v) in acc.iter_mut().zip(row_slice) {
                *dst += v * v;
            }
        }
        let out_slice = output.as_mut_slice();
        for (&val, &g) in acc.iter().zip(&self.global_pose_cols) {
            out_slice[g] += val;
        }
    }

    /// Write `Q₂ᵀ J_p` and `Q₂ᵀ r` into caller buffers starting at row `start`.
    /// # Panics
    /// Requires output space for the reduced rows at `start`.
    pub fn write_reduced_system(
        &self,
        jacobian: &mut DMatrix<S>,
        residual: &mut DVector<S>,
        start: usize,
    ) {
        assert_eq!(jacobian.ncols(), self.padding_index);
        let rows = self.num_q2_rows();
        let ncols = self.ncols;
        let j_nrows = jacobian.nrows();
        let j_data = jacobian.as_mut_slice();
        let r_data = residual.as_mut_slice();
        for r in 0..rows {
            let row_slice = &self.storage[(3 + r) * ncols..(4 + r) * ncols];
            let dst_row = start + r;
            for (local_col, &global_col) in self.global_pose_cols.iter().enumerate() {
                j_data[global_col * j_nrows + dst_row] = row_slice[local_col];
            }
            r_data[dst_row] = row_slice[self.residual_col];
        }
    }

    pub fn add_dense_h_b(&self, hessian: &mut DMatrix<S>, rhs: &mut DVector<S>) {
        let mut scratch = GramScratch::default();
        self.accumulate_normal_equations::<true>(hessian, rhs, &mut scratch);
    }

    /// Accumulate only the diagonal and strictly lower triangle of `H` plus `b`
    /// using caller-owned scratch storage to avoid per-landmark buffer zeroing.
    /// Callers must mirror the lower triangle to the upper triangle after reducing all blocks.
    pub(crate) fn add_dense_h_b_lower_with_scratch(
        &self,
        hessian: &mut DMatrix<S>,
        rhs: &mut DVector<S>,
        scratch: &mut GramScratch<S>,
    ) {
        self.accumulate_normal_equations::<false>(hessian, rhs, scratch);
    }

    #[inline]
    #[expect(
        clippy::too_many_lines,
        reason = "Fuses faer SYRK dispatch, fallback, and 6x6 block scatter"
    )]
    fn accumulate_normal_equations<const BOTH_TRIANGLES: bool>(
        &self,
        hessian: &mut DMatrix<S>,
        rhs: &mut DVector<S>,
        scratch: &mut GramScratch<S>,
    ) {
        // Without landmark damping, the trailing 3 rows (`num_q2_rows..nrows`) are identically zero.
        let end_row = if self.has_landmark_damping() {
            self.nrows
        } else {
            self.num_q2_rows()
        };
        if end_row <= 3 {
            return;
        }
        let m = end_row - 3;
        let ncols = self.ncols;
        let p = self.landmark_col;
        let res_col = self.residual_col;
        if p == 0 {
            return;
        }

        if scratch.h.len() < p * p {
            scratch.h.resize(p * p, S::zero());
        }
        if scratch.b.len() < p {
            scratch.b.resize(p, S::zero());
        }

        let used_faer = if let (Some(src), Some(h_buf), Some(b_buf)) = (
            (&self.storage as &dyn Any).downcast_ref::<Vec<f32>>(),
            (&mut scratch.h as &mut dyn Any).downcast_mut::<Vec<f32>>(),
            (&mut scratch.b as &mut dyn Any).downcast_mut::<Vec<f32>>(),
        ) {
            faer_syrk_and_gemv(
                &src[3 * ncols..end_row * ncols],
                m,
                ncols,
                p,
                res_col,
                &mut h_buf[..p * p],
                &mut b_buf[..p],
            );
            true
        } else if let (Some(src), Some(h_buf), Some(b_buf)) = (
            (&self.storage as &dyn Any).downcast_ref::<Vec<f64>>(),
            (&mut scratch.h as &mut dyn Any).downcast_mut::<Vec<f64>>(),
            (&mut scratch.b as &mut dyn Any).downcast_mut::<Vec<f64>>(),
        ) {
            faer_syrk_and_gemv(
                &src[3 * ncols..end_row * ncols],
                m,
                ncols,
                p,
                res_col,
                &mut h_buf[..p * p],
                &mut b_buf[..p],
            );
            true
        } else {
            false
        };

        if !used_faer {
            let local_h = &mut scratch.h[..p * p];
            let local_b = &mut scratch.b[..p];
            local_h.fill(S::zero());
            local_b.fill(S::zero());
            for row in 3..end_row {
                let base = row * ncols;
                let j_row = &self.storage[base..base + p];
                let r_val = self.storage[base + res_col];
                for (b, &jv) in local_b.iter_mut().zip(j_row) {
                    *b += jv * r_val;
                }
                for c in 0..p {
                    let jc = j_row[c];
                    let dst = &mut local_h[c * p + c..(c + 1) * p];
                    for (d, &s) in dst.iter_mut().zip(&j_row[c..p]) {
                        *d += jc * s;
                    }
                }
            }
        }

        // Scatter 6×6 pose blocks directly into column-major `H` (contiguous 6-element runs).
        let local_h = &scratch.h[..p * p];
        let local_b = &scratch.b[..p];
        let h_nrows = hessian.nrows();
        let h_data = hessian.as_mut_slice();
        let b_data = rhs.as_mut_slice();
        for (bc, &global_col_base) in self.pose_offsets.iter().enumerate() {
            let local_col_base = bc * POSE_SIZE;
            for k in 0..POSE_SIZE {
                b_data[global_col_base + k] += local_b[local_col_base + k];
            }
            // Diagonal 6×6 block (lower triangle + diagonal).
            for dc in 0..POSE_SIZE {
                let g_col = global_col_base + dc;
                let col_off = g_col * h_nrows;
                let src_col = (local_col_base + dc) * p;
                h_data[col_off + g_col] += local_h[src_col + local_col_base + dc];
                for dr in dc + 1..POSE_SIZE {
                    let val = local_h[src_col + local_col_base + dr];
                    let g_row = global_col_base + dr;
                    h_data[col_off + g_row] += val;
                    if BOTH_TRIANGLES {
                        h_data[g_row * h_nrows + g_col] += val;
                    }
                }
            }
            // Strictly lower off-diagonal 6×6 blocks (contiguous 6-element column slices).
            for (br, &global_row_base) in self.pose_offsets.iter().enumerate().skip(bc + 1) {
                let local_row_base = br * POSE_SIZE;
                for dc in 0..POSE_SIZE {
                    let g_col = global_col_base + dc;
                    let src = &local_h[(local_col_base + dc) * p + local_row_base
                        ..(local_col_base + dc) * p + local_row_base + POSE_SIZE];
                    let dst = &mut h_data[g_col * h_nrows + global_row_base
                        ..g_col * h_nrows + global_row_base + POSE_SIZE];
                    for (d, &s) in dst.iter_mut().zip(src) {
                        *d += s;
                    }
                    if BOTH_TRIANGLES {
                        for (dr, &s) in src.iter().enumerate() {
                            h_data[(global_row_base + dr) * h_nrows + g_col] += s;
                        }
                    }
                }
            }
        }
    }

    /// Re-evaluates only the reprojection residuals at the current pose/landmark state,
    /// applies the saved Householder `Qᵀ` reflectors to the single residual column,
    /// updates `storage[:, residual_col]` for subsequent `back_substitute`, and accumulates
    /// `J_p2ᵀ r_2` into `rhs` (Chord Gauss-Newton step).
    #[expect(
        clippy::too_many_lines,
        reason = "Fuses residual reprojection, saved QR apply, and RHS scatter"
    )]
    pub(crate) fn update_residual_and_rhs(
        &mut self,
        point: &Keypoint<S>,
        calibration: &Calibration<S>,
        relative_poses: &[RelPoseLin<S>],
        rhs: &mut DVector<S>,
    ) -> (S, bool) {
        debug_assert_eq!(self.state, State::Marginalized);
        debug_assert!(!self.has_landmark_damping());
        debug_assert!(self.options.use_householder);

        let rows = self.num_q2_rows();
        let ncols = self.ncols;
        let p = self.landmark_col;
        let res_col = self.residual_col;
        let dummy_unproj = SMatrix::<S, 4, 2>::zeros();
        let mut host_ray = StereographicParam::unproject(&point.direction, None);
        host_ray[3] = point.inv_dist;

        let huber = self.options.huber_parameter;
        let huber_sq = huber * huber;
        let obs_std_dev = self.options.obs_std_dev;
        let obs_var = obs_std_dev * obs_std_dev;
        let half = S::from_f64_lossy(0.5);
        let two = S::from_f64_lossy(2.0);

        let mut stack_r = [S::zero(); STACK_ROWS];
        let mut heap_r = Vec::new();
        let r_col: &mut [S] = if rows <= STACK_ROWS {
            &mut stack_r[..rows]
        } else {
            heap_r.resize(rows, S::zero());
            &mut heap_r[..rows]
        };

        let mut error_sum = S::zero();
        let mut all_finite = true;
        for (index, observation) in self.observations.iter().enumerate() {
            if observation.target_local_col.is_none() {
                continue;
            }
            let relative = &relative_poses[observation.pair_index];
            let mut residual = Vector2::zeros();
            let valid = linearize_point_precomputed(
                &observation.pixel,
                &host_ray,
                &dummy_unproj,
                &relative.t_t_h,
                &calibration.intrinsics[observation.cam_id],
                &mut residual,
                None,
                None,
                None,
            );
            if self.options.use_valid_projections_only && !valid {
                continue;
            }
            if !valid {
                all_finite = false;
                continue;
            }
            let squared = residual.norm_squared();
            let weight = if huber > S::zero() && squared > huber_sq {
                huber / squared.sqrt()
            } else {
                S::one()
            };
            let error = if huber > S::zero() {
                half * (two - weight) * weight * squared
            } else {
                half * squared
            };
            let sqrt_weight = weight.sqrt() / obs_std_dev;
            error_sum += error / obs_var;
            r_col[index * 2] = residual[0] * sqrt_weight;
            r_col[index * 2 + 1] = residual[1] * sqrt_weight;
        }

        // Apply saved Householder Qᵀ to the single residual column.
        let mut ess_off = 0;
        for column in 0..3 {
            let tail_len = rows - column - 1;
            let tau = self.q_tau[column];
            let ess = &self.q_ess[ess_off..ess_off + tail_len];
            ess_off += tail_len;
            if tail_len == 0 {
                r_col[column] *= S::one() - tau;
            } else if tau != S::zero() {
                let mut dot = S::zero();
                for (r, &e) in ess.iter().enumerate() {
                    dot += e * r_col[column + 1 + r];
                }
                dot += r_col[column];
                r_col[column] -= tau * dot;
                for (r, &e) in ess.iter().enumerate() {
                    r_col[column + 1 + r] -= (tau * e) * dot;
                }
            }
        }

        // Store updated Qᵀ r back so `back_substitute` uses exact Chord residuals.
        for (row, &rv) in r_col.iter().enumerate() {
            self.storage[row * ncols + res_col] = rv;
        }

        if p > 0 && rows > 3 {
            let mut stack_b = [S::zero(); STACK_COLS];
            let mut heap_b = Vec::new();
            let local_b: &mut [S] = if p <= STACK_COLS {
                &mut stack_b[..p]
            } else {
                heap_b.resize(p, S::zero());
                &mut heap_b[..p]
            };
            for (row, &rv) in r_col.iter().enumerate().skip(3) {
                let j_row = &self.storage[row * ncols..row * ncols + p];
                for (dst, &jv) in local_b.iter_mut().zip(j_row) {
                    *dst += jv * rv;
                }
            }
            let b_data = rhs.as_mut_slice();
            for (bc, &g_c0) in self.pose_offsets.iter().enumerate() {
                let l_c0 = bc * POSE_SIZE;
                for k in 0..POSE_SIZE {
                    b_data[g_c0 + k] += local_b[l_c0 + k];
                }
            }
        }
        (error_sum, all_finite)
    }

    /// Fast `O(3p)` back-substitution when the landmark block has no landmark damping:
    /// updates the landmark from rows `0..3` and returns `0.5 * ||r_1||²`, letting the
    /// caller compute the exact total quadratic model decrease directly from `(H, b)`.
    pub(crate) fn back_substitute_undamped(
        &self,
        point: &mut Keypoint<S>,
        pose_increment: &DVector<S>,
    ) -> S {
        debug_assert_eq!(self.state, State::Marginalized);
        debug_assert!(!self.has_landmark_damping());

        let ncols = self.ncols;
        let p = self.landmark_col;
        let res_col = self.residual_col;
        let pose_inc_slice = pose_increment.as_slice();

        let mut stack_inc = [S::zero(); STACK_COLS];
        let mut heap_inc = Vec::new();
        let local_inc: &mut [S] = if p <= STACK_COLS {
            &mut stack_inc[..p]
        } else {
            heap_inc.resize(p, S::zero());
            &mut heap_inc[..p]
        };
        for (dst, &g) in local_inc.iter_mut().zip(&self.global_pose_cols) {
            *dst = pose_inc_slice[g];
        }

        let mut rhs = [S::zero(); 3];
        let mut r1_sq = S::zero();
        for (r, rhs_entry) in rhs.iter_mut().enumerate() {
            let row_slice = &self.storage[r * ncols..r * ncols + p];
            let mut sum = S::zero();
            for (&inc, &val) in local_inc.iter().zip(row_slice) {
                sum += inc * val;
            }
            let r_val = self.storage[r * ncols + res_col];
            *rhs_entry = sum + r_val;
            r1_sq += r_val * r_val;
        }

        let mut increment = Vector3::zeros();
        for r in (0..3).rev() {
            let base = r * ncols + self.landmark_col;
            let mut sum = S::zero();
            for c in r + 1..3 {
                sum += self.storage[base + c] * increment[c];
            }
            increment[r] = (rhs[r] - sum) / self.storage[base + r];
        }
        increment = -increment;
        if !increment
            .iter()
            .chain(point.direction.iter())
            .all(nalgebra::ComplexField::is_finite)
            || !point.inv_dist.is_finite()
        {
            log::error!("Numerical failure in landmark back-substitution");
        }
        increment.component_mul_assign(&self.landmark_scaling);
        point.direction += increment.fixed_rows::<2>(0);
        let distance = point.inv_dist + increment[2];
        point.inv_dist = if distance > S::zero() {
            distance
        } else {
            S::zero()
        };
        S::from_f64_lossy(0.5) * r1_sq
    }

    /// # Panics
    /// Requires a marginalized block, matching landmark and full pose increment.
    pub fn back_substitute(
        &mut self,
        point: &mut Keypoint<S>,
        pose_increment: &DVector<S>,
        model_decrease: &mut S,
    ) {
        assert_eq!(self.state, State::Marginalized);
        assert_eq!(point.host_kf_id, self.host);
        assert_eq!(pose_increment.len(), self.padding_index);

        let ncols = self.ncols;
        let p = self.landmark_col;
        let res_col = self.residual_col;
        let pose_inc_slice = pose_increment.as_slice();

        let mut stack_inc = [S::zero(); STACK_COLS];
        let mut heap_inc = Vec::new();
        let local_inc: &mut [S] = if p <= STACK_COLS {
            &mut stack_inc[..p]
        } else {
            heap_inc.resize(p, S::zero());
            &mut heap_inc[..p]
        };
        for (dst, &g) in local_inc.iter_mut().zip(&self.global_pose_cols) {
            *dst = pose_inc_slice[g];
        }

        let mut rhs = [S::zero(); 3];
        for (r, rhs_entry) in rhs.iter_mut().enumerate() {
            let row_slice = &self.storage[r * ncols..r * ncols + p];
            let mut sum = S::zero();
            for (&inc, &val) in local_inc.iter().zip(row_slice) {
                sum += inc * val;
            }
            *rhs_entry = sum + self.storage[r * ncols + res_col];
        }

        let mut increment = Vector3::zeros();
        for r in (0..3).rev() {
            let base = r * ncols + self.landmark_col;
            let mut sum = S::zero();
            for c in r + 1..3 {
                sum += self.storage[base + c] * increment[c];
            }
            increment[r] = (rhs[r] - sum) / self.storage[base + r];
        }
        increment = -increment;
        self.set_landmark_damping(S::zero());

        let rows = self.num_q2_rows();
        let half = S::from_f64_lossy(0.5);
        let mut change = S::zero();
        for r in 0..rows {
            let base = r * ncols;
            let row_slice = &self.storage[base..base + p];
            let mut proj = S::zero();
            for (&inc, &val) in local_inc.iter().zip(row_slice) {
                proj += inc * val;
            }
            if r < 3 {
                let lbase = base + self.landmark_col;
                let mut sum = S::zero();
                for c in r..3 {
                    sum += self.storage[lbase + c] * increment[c];
                }
                proj += sum;
            }
            change += proj * (half * proj + self.storage[base + res_col]);
        }
        *model_decrease -= change;
        if !increment
            .iter()
            .chain(point.direction.iter())
            .all(nalgebra::ComplexField::is_finite)
            || !point.inv_dist.is_finite()
        {
            log::error!("Numerical failure in landmark back-substitution");
        }
        increment.component_mul_assign(&self.landmark_scaling);
        point.direction += increment.fixed_rows::<2>(0);
        let distance = point.inv_dist + increment[2];
        point.inv_dist = if distance > S::zero() {
            distance
        } else {
            S::zero()
        };
    }
}

#[expect(
    clippy::many_single_char_names,
    reason = "Uses the original Givens rotation notation"
)]
fn givens<S: BasaltScalar>(p: S, q: S) -> (S, S) {
    if q == S::zero() {
        (if p < S::zero() { -S::one() } else { S::one() }, S::zero())
    } else if p == S::zero() {
        (S::zero(), if q < S::zero() { S::one() } else { -S::one() })
    } else if p.abs() > q.abs() {
        let t = q / p;
        let mut u = (S::one() + t * t).sqrt();
        if p < S::zero() {
            u = -u;
        }
        let c = S::one() / u;
        (c, -t * c)
    } else {
        let t = p / q;
        let mut u = (S::one() + t * t).sqrt();
        if q < S::zero() {
            u = -u;
        }
        let s = -S::one() / u;
        (-t * s, s)
    }
}

fn rotate_row_major<S: BasaltScalar>(
    storage: &mut [S],
    ncols: usize,
    first: usize,
    second: usize,
    (c, s): (S, S),
) {
    debug_assert_ne!(first, second);
    let (lo, hi) = if first < second {
        (first, second)
    } else {
        (second, first)
    };
    let (head, tail) = storage.split_at_mut(hi * ncols);
    let (row_first, row_second) = if first < second {
        (&mut head[lo * ncols..(lo + 1) * ncols], &mut tail[..ncols])
    } else {
        (&mut tail[..ncols], &mut head[lo * ncols..(lo + 1) * ncols])
    };
    for (x, y) in row_first.iter_mut().zip(row_second.iter_mut()) {
        let xv = *x;
        let yv = *y;
        *x = c * xv + s * yv;
        *y = -s * xv + c * yv;
    }
}
