//! Real dynamic specialization of Eigen 5.0.1 lower-triangle pivoted LDLT.
use firefly_camera_models::scalar::BasaltScalar;
use nalgebra::{DMatrix, DVector};

#[derive(Clone, Debug)]
pub struct Ldlt<S: BasaltScalar> {
    matrix: DMatrix<S>,
    transpositions: Vec<usize>,
}
impl<S: BasaltScalar> Ldlt<S> {
    /// Factor using only the lower triangle and diagonal, as Eigen does.
    /// # Panics
    /// Panics if the matrix is not square.
    #[must_use]
    pub fn new(mut matrix: DMatrix<S>) -> Self {
        assert!(matrix.is_square());
        let size = matrix.nrows();
        let mut transpositions: Vec<_> = (0..size).collect();
        let mut temp = vec![S::zero(); size];
        let mut update_col = vec![S::zero(); size];
        let data = matrix.as_mut_slice();
        for k in 0..size {
            let mut pivot = k;
            let mut max_diag = data[k * size + k].abs();
            for i in k + 1..size {
                let diag = data[i * size + i].abs();
                if diag > max_diag {
                    max_diag = diag;
                    pivot = i;
                }
            }
            transpositions[k] = pivot;
            if k != pivot {
                for j in 0..k {
                    data.swap(j * size + k, j * size + pivot);
                }
                for i in pivot + 1..size {
                    data.swap(k * size + i, pivot * size + i);
                }
                data.swap(k * size + k, pivot * size + pivot);
                for i in k + 1..pivot {
                    data.swap(k * size + i, i * size + pivot);
                }
            }
            let mut update = S::zero();
            for (j, temp_j) in temp.iter_mut().enumerate().take(k) {
                let l_kj = data[j * size + k];
                let d_l = data[j * size + j] * l_kj;
                *temp_j = d_l;
                update += l_kj * d_l;
            }
            data[k * size + k] -= update;
            if k + 1 < size {
                let len = size - (k + 1);
                let upd = &mut update_col[..len];
                upd.fill(S::zero());
                for (j, &tj) in temp.iter().enumerate().take(k) {
                    let col_j = &data[j * size + k + 1..(j + 1) * size];
                    for (dst, &src) in upd.iter_mut().zip(col_j) {
                        *dst += src * tj;
                    }
                }
                let col_k = &mut data[k * size + k + 1..(k + 1) * size];
                for (dst, &u) in col_k.iter_mut().zip(upd.iter()) {
                    *dst -= u;
                }
            }
            let diagonal = data[k * size + k];
            let valid = diagonal.abs() > S::zero();
            if k == 0 && !valid {
                transpositions = (0..size).collect();
                break;
            }
            if valid && k + 1 < size {
                for entry in &mut data[k * size + k + 1..(k + 1) * size] {
                    *entry /= diagonal;
                }
            }
        }
        Self {
            matrix,
            transpositions,
        }
    }
    #[must_use]
    pub fn diagonal(&self) -> DVector<S> {
        self.matrix.diagonal()
    }
    #[must_use]
    pub fn lower(&self) -> DMatrix<S> {
        DMatrix::from_fn(self.matrix.nrows(), self.matrix.ncols(), |r, c| {
            match r.cmp(&c) {
                std::cmp::Ordering::Greater => self.matrix[(r, c)],
                std::cmp::Ordering::Equal => S::one(),
                std::cmp::Ordering::Less => S::zero(),
            }
        })
    }
    /// Apply the pivot transpositions P on the left.
    /// # Panics
    /// Panics if the matrix row count differs from the decomposition size.
    pub fn permute_rows(&self, rhs: &mut DMatrix<S>) {
        assert_eq!(rhs.nrows(), self.matrix.nrows());
        for (row, &pivot) in self.transpositions.iter().enumerate() {
            rhs.swap_rows(row, pivot);
        }
    }
    /// Solve L X = B for the unit lower-triangular factor.
    /// # Panics
    /// Panics if the matrix row count differs from the decomposition size.
    pub fn solve_lower(&self, rhs: &mut DMatrix<S>) {
        assert_eq!(rhs.nrows(), self.matrix.nrows());
        for row in 0..rhs.nrows() {
            for col in 0..rhs.ncols() {
                let mut update = S::zero();
                for j in 0..row {
                    update += self.matrix[(row, j)] * rhs[(j, col)];
                }
                rhs[(row, col)] -= update;
            }
        }
    }
    /// Solve using Eigen's diagonal pseudo-inverse cutoff at the smallest normal value.
    /// # Panics
    /// Panics if the right-hand side row count differs from the decomposition size.
    #[must_use]
    pub fn solve(&self, rhs: &DMatrix<S>) -> DMatrix<S> {
        let mut result = rhs.clone();
        self.permute_rows(&mut result);
        if result.ncols() == 1 {
            self.solve_lower(&mut result);
        } else {
            // Eigen's column-major multiple-RHS triangular kernel updates each
            // remaining entry after each pivot, rather than accumulating a dot.
            let panel = if std::mem::size_of::<S>() == 4 { 8 } else { 4 };
            for start in (0..result.nrows()).step_by(panel) {
                let end = (start + panel).min(result.nrows());
                for pivot in start..end {
                    for col in 0..result.ncols() {
                        let value = result[(pivot, col)];
                        for row in pivot + 1..end {
                            result[(row, col)] -= value * self.matrix[(row, pivot)];
                        }
                    }
                }
                for row in end..result.nrows() {
                    for col in 0..result.ncols() {
                        let mut update = S::zero();
                        for pivot in start..end {
                            update += self.matrix[(row, pivot)] * result[(pivot, col)];
                        }
                        result[(row, col)] -= update;
                    }
                }
            }
        }
        for row in 0..result.nrows() {
            let diagonal = self.matrix[(row, row)];
            for col in 0..result.ncols() {
                result[(row, col)] = if diagonal.abs() > S::min_positive_value() {
                    result[(row, col)] / diagonal
                } else {
                    S::zero()
                };
            }
        }
        for row in (0..result.nrows()).rev() {
            for col in 0..result.ncols() {
                let mut update = S::zero();
                for j in row + 1..result.nrows() {
                    update += self.matrix[(j, row)] * result[(j, col)];
                }
                result[(row, col)] -= update;
            }
        }
        for (row, &pivot) in self.transpositions.iter().enumerate().rev() {
            result.swap_rows(row, pivot);
        }
        result
    }
    /// Vector specialization of [`Self::solve`].
    /// # Panics
    /// Panics if the vector length differs from the decomposition size.
    #[must_use]
    pub fn solve_vector(&self, rhs: &DVector<S>) -> DVector<S> {
        let size = self.matrix.nrows();
        assert_eq!(rhs.len(), size);
        let mut result = rhs.clone();
        let x = result.as_mut_slice();
        let data = self.matrix.as_slice();
        for (row, &pivot) in self.transpositions.iter().enumerate() {
            x.swap(row, pivot);
        }
        // Forward substitution L y = P b (column-major AXPY).
        for j in 0..size {
            let xj = x[j];
            if j + 1 < size {
                let col_j = &data[j * size + j + 1..(j + 1) * size];
                for (dst, &l_ij) in x[j + 1..size].iter_mut().zip(col_j) {
                    *dst -= l_ij * xj;
                }
            }
        }
        // Diagonal scaling D z = y.
        let min_pos = S::min_positive_value();
        for (row, entry) in x.iter_mut().enumerate() {
            let diagonal = data[row * size + row];
            *entry = if diagonal.abs() > min_pos {
                *entry / diagonal
            } else {
                S::zero()
            };
        }
        // Back substitution L^T w = z (column-major dot).
        for row in (0..size).rev() {
            if row + 1 < size {
                let col_row = &data[row * size + row + 1..(row + 1) * size];
                let mut update = S::zero();
                for (&l_jr, &xj) in col_row.iter().zip(&x[row + 1..size]) {
                    update += l_jr * xj;
                }
                x[row] -= update;
            }
        }
        for (row, &pivot) in self.transpositions.iter().enumerate().rev() {
            x.swap(row, pivot);
        }
        result
    }
}
