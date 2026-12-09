use crate::utils::{
    complete_orthogonal_decomposition::{CompleteOrthogonalDecomposition, machine_epsilon},
    ldlt::Ldlt,
};
use firefly_camera_models::scalar::BasaltScalar;
use nalgebra::{DMatrix, DVector};
use std::{collections::BTreeSet, marker::PhantomData};

/// Marginalization in normal-equation and square-root representations.
pub struct MargHelper<S: BasaltScalar>(PhantomData<S>);
impl<S: BasaltScalar> MargHelper<S> {
    fn validate(columns: usize, keep: &BTreeSet<usize>, marg: &BTreeSet<usize>) {
        assert_eq!(keep.len() + marg.len(), columns);
        assert!(keep.is_disjoint(marg));
        assert!(keep.iter().chain(marg).all(|&i| i < columns));
    }
    /// Schur elimination with the original complete-orthogonal pseudoinverse.
    /// Consumes the numeric contents of `h` and `b`, leaving empty inputs.
    /// # Panics
    /// Requires a square system and disjoint index sets partitioning all columns.
    pub fn marginalize_sq_to_sq(
        h: &mut DMatrix<S>,
        b: &mut DVector<S>,
        keep: &BTreeSet<usize>,
        marg: &BTreeSet<usize>,
    ) -> (DMatrix<S>, DVector<S>) {
        Self::validate(h.ncols(), keep, marg);
        assert!(h.is_square());
        assert_eq!(h.nrows(), b.len());
        let indices: Vec<_> = keep.iter().chain(marg).copied().collect();
        let k = keep.len();
        let m = marg.len();
        let permuted = DMatrix::from_fn(h.nrows(), h.ncols(), |r, c| h[(indices[r], indices[c])]);
        let rhs = DVector::from_fn(b.len(), |r, _| b[indices[r]]);
        let eliminated = permuted.view((k, k), (m, m)).into_owned();
        let inverse = CompleteOrthogonalDecomposition::new(eliminated).pseudo_inverse();
        let cross = permuted.view((0, k), (k, m)) * inverse;
        let result_h = permuted.view((0, 0), (k, k)) - &cross * permuted.view((k, 0), (m, k));
        let result_b = rhs.rows(0, k) - cross * rhs.rows(k, m);
        *h = DMatrix::zeros(0, 0);
        *b = DVector::zeros(0);
        (result_h, result_b)
    }
    /// Schur elimination followed by the original pivoted-LDLT square root.
    /// Negative LDLT pivots are clamped to zero before taking their square root.
    /// # Panics
    /// Requires the same partition and dimensions as [`Self::marginalize_sq_to_sq`].
    pub fn marginalize_sq_to_sqrt(
        h: &mut DMatrix<S>,
        b: &mut DVector<S>,
        keep: &BTreeSet<usize>,
        marg: &BTreeSet<usize>,
    ) -> (DMatrix<S>, DVector<S>) {
        let (reduced_h, reduced_b) = Self::marginalize_sq_to_sq(h, b, keep, marg);
        let size = keep.len();
        let ldlt = Ldlt::new(reduced_h);
        let diagonal = ldlt
            .diagonal()
            .map(|v| if v < S::zero() { S::zero() } else { v }.sqrt());
        let mut root = DMatrix::identity(size, size);
        ldlt.permute_rows(&mut root);
        root = ldlt.lower().transpose() * root;
        for row in 0..size {
            root.row_mut(row).scale_mut(diagonal[row]);
        }
        let mut rhs = DMatrix::from_column_slice(size, 1, reduced_b.as_slice());
        ldlt.permute_rows(&mut rhs);
        ldlt.solve_lower(&mut rhs);
        let minimum = S::min_positive_value().sqrt();
        for row in 0..size {
            rhs[(row, 0)] = if diagonal[row] > minimum {
                rhs[(row, 0)] / diagonal[row]
            } else {
                S::zero()
            };
        }
        (root, rhs.column(0).into_owned())
    }
    /// Ordered Householder elimination with the upstream absolute rank threshold.
    /// The residual retains at least one row, even for a rank-zero result.
    /// # Panics
    /// Requires matching nonempty row dimensions and a complete column partition.
    #[expect(
        clippy::too_many_lines,
        reason = "4-column unrolled Householder reduction with sparse non-zero bounds"
    )]
    pub fn marginalize_sqrt_to_sqrt(
        jacobian: &mut DMatrix<S>,
        residual: &mut DVector<S>,
        keep: &BTreeSet<usize>,
        marg: &BTreeSet<usize>,
    ) -> (DMatrix<S>, DVector<S>) {
        Self::validate(jacobian.ncols(), keep, marg);
        assert_eq!(jacobian.nrows(), residual.len());
        assert!(jacobian.nrows() > 0);
        let indices: Vec<_> = marg.iter().chain(keep).copied().collect();
        let rows = jacobian.nrows();
        let cols = jacobian.ncols();
        let src_data = jacobian.as_slice();
        let mut matrix = DMatrix::zeros(rows, cols);
        {
            let dst_data = matrix.as_mut_slice();
            for (c, &src_c) in indices.iter().enumerate() {
                dst_data[c * rows..(c + 1) * rows]
                    .copy_from_slice(&src_data[src_c * rows..(src_c + 1) * rows]);
            }
        }
        let mut rhs_data = residual.as_slice().to_vec();
        let mut marg_rank = 0;
        let mut total_rank = 0;
        let threshold = machine_epsilon::<S>().sqrt();
        let min_pos = S::min_positive_value();
        let mut essential = Vec::with_capacity(rows);
        let mat_data = matrix.as_mut_slice();

        for col in 0..cols {
            if total_rank >= rows {
                break;
            }
            let remaining = rows - total_rank;
            let tail_len = remaining - 1;
            let col_start = col * rows + total_rank;
            let col_slice = &mat_data[col_start..col_start + remaining];
            let first = col_slice[0];
            let mut tail_squared = S::zero();
            for &v in &col_slice[1..] {
                tail_squared += v * v;
            }
            essential.clear();
            let (tau, beta) = if tail_squared <= min_pos {
                essential.resize(tail_len, S::zero());
                (S::zero(), first)
            } else {
                let mut beta = (first * first + tail_squared).sqrt();
                if first >= S::zero() {
                    beta = -beta;
                }
                let inv_denom = S::one() / (first - beta);
                essential.extend(col_slice[1..].iter().map(|&v| v * inv_denom));
                ((beta - first) / beta, beta)
            };

            if beta.abs() > threshold {
                mat_data[col_start] = beta;
                if tail_len == 0 {
                    let factor = S::one() - tau;
                    for c in col + 1..cols {
                        mat_data[c * rows + total_rank] *= factor;
                    }
                    rhs_data[total_rank] *= factor;
                } else if tau != S::zero() {
                    // Trim leading and trailing zero entries in `essential` to exploit
                    // block sparsity of the stacked square-root system.
                    let mut nz_start = 0;
                    while nz_start < tail_len && essential[nz_start] == S::zero() {
                        nz_start += 1;
                    }
                    let mut nz_end = tail_len;
                    while nz_end > nz_start && essential[nz_end - 1] == S::zero() {
                        nz_end -= 1;
                    }
                    let ess_nz = &essential[nz_start..nz_end];

                    let mut c = col + 1;
                    while c + 4 <= cols {
                        let base0 = c * rows + total_rank;
                        let (s0, rest) =
                            mat_data[base0..base0 + 3 * rows + remaining].split_at_mut(rows);
                        let (s1, rest) = rest.split_at_mut(rows);
                        let (s2, s3) = rest.split_at_mut(rows);
                        let t0 = &mut s0[..remaining];
                        let t1 = &mut s1[..remaining];
                        let t2 = &mut s2[..remaining];
                        let t3 = &mut s3[..remaining];
                        let mut d0 = S::zero();
                        let mut d1 = S::zero();
                        let mut d2 = S::zero();
                        let mut d3 = S::zero();
                        let off = 1 + nz_start;
                        let sl0 = &t0[off..off + ess_nz.len()];
                        let sl1 = &t1[off..off + ess_nz.len()];
                        let sl2 = &t2[off..off + ess_nz.len()];
                        let sl3 = &t3[off..off + ess_nz.len()];
                        for i in 0..ess_nz.len() {
                            let e = ess_nz[i];
                            d0 += e * sl0[i];
                            d1 += e * sl1[i];
                            d2 += e * sl2[i];
                            d3 += e * sl3[i];
                        }
                        d0 += t0[0];
                        d1 += t1[0];
                        d2 += t2[0];
                        d3 += t3[0];
                        let sc0 = tau * d0;
                        let sc1 = tau * d1;
                        let sc2 = tau * d2;
                        let sc3 = tau * d3;
                        if d0 != S::zero() || d1 != S::zero() || d2 != S::zero() || d3 != S::zero()
                        {
                            t0[0] -= sc0;
                            t1[0] -= sc1;
                            t2[0] -= sc2;
                            t3[0] -= sc3;
                            let m0 = &mut t0[off..off + ess_nz.len()];
                            let m1 = &mut t1[off..off + ess_nz.len()];
                            let m2 = &mut t2[off..off + ess_nz.len()];
                            let m3 = &mut t3[off..off + ess_nz.len()];
                            for i in 0..ess_nz.len() {
                                let e = ess_nz[i];
                                m0[i] -= sc0 * e;
                                m1[i] -= sc1 * e;
                                m2[i] -= sc2 * e;
                                m3[i] -= sc3 * e;
                            }
                        }
                        c += 4;
                    }
                    while c < cols {
                        let start = c * rows + total_rank;
                        let target = &mut mat_data[start..start + remaining];
                        let off = 1 + nz_start;
                        let mut dot = S::zero();
                        for (&e, &v) in ess_nz.iter().zip(&target[off..off + ess_nz.len()]) {
                            dot += e * v;
                        }
                        dot += target[0];
                        if dot != S::zero() {
                            let scaled = tau * dot;
                            target[0] -= scaled;
                            for (v, &e) in target[off..off + ess_nz.len()].iter_mut().zip(ess_nz) {
                                *v -= scaled * e;
                            }
                        }
                        c += 1;
                    }
                    let target = &mut rhs_data[total_rank..total_rank + remaining];
                    let off = 1 + nz_start;
                    let mut dot = S::zero();
                    for (&e, &v) in ess_nz.iter().zip(&target[off..off + ess_nz.len()]) {
                        dot += e * v;
                    }
                    dot += target[0];
                    if dot != S::zero() {
                        let scaled = tau * dot;
                        target[0] -= scaled;
                        for (v, &e) in target[off..off + ess_nz.len()].iter_mut().zip(ess_nz) {
                            *v -= scaled * e;
                        }
                    }
                }
                total_rank += 1;
            } else {
                mat_data[col_start] = S::zero();
            }
            // Reflector vectors are overwritten starting after the original pivot row.
            let pivot_row = rows - remaining;
            mat_data[col * rows + pivot_row + 1..(col + 1) * rows].fill(S::zero());
            if col + 1 == marg.len() {
                marg_rank = total_rank;
            }
        }
        let valid_rows = (total_rank - marg_rank).max(1);
        assert!(marg_rank + valid_rows <= rows);
        let root = matrix
            .view((marg_rank, marg.len()), (valid_rows, keep.len()))
            .into_owned();
        let rhs = DVector::from_column_slice(&rhs_data[marg_rank..marg_rank + valid_rows]);
        *jacobian = DMatrix::zeros(0, 0);
        *residual = DVector::zeros(0);
        (root, rhs)
    }
}
