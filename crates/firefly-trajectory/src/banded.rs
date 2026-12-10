//! 无主元带形 LU；带存储布局见 [`BandedMatrix`]，分解复杂度为 `O(lower_bw·upper_bw·N)`。
//! 转置系统复用原 LU（`Aᵀ = UᵀLᵀ`），不额外分解。

use firefly_error::{Error, ErrorKind, Result};
use nalgebra::DMatrix;

/// 带形矩阵按列连续存储：`data[j * width + (i + upper_bw - j)]`，`width = lower_bw + upper_bw + 1`。
#[derive(Debug, Clone)]
pub struct BandedMatrix {
    n: usize,
    lower_bw: usize,
    upper_bw: usize,
    data: Vec<f64>,
}

impl BandedMatrix {
    pub fn new(n: usize, lower_bw: usize, upper_bw: usize) -> Self {
        Self {
            n,
            lower_bw,
            upper_bw,
            data: vec![0.0; n * (lower_bw + upper_bw + 1)],
        }
    }

    /// 复位到指定形状：形状不变时只清零，复用已有存储。
    pub fn reset(&mut self, n: usize, lower_bw: usize, upper_bw: usize) {
        if self.n == n && self.lower_bw == lower_bw && self.upper_bw == upper_bw {
            self.data.fill(0.0);
        } else {
            *self = Self::new(n, lower_bw, upper_bw);
        }
    }

    #[inline]
    fn idx(&self, i: usize, j: usize) -> usize {
        j * (self.lower_bw + self.upper_bw + 1) + (i + self.upper_bw - j)
    }

    /// 设置元素；带外位置静默忽略。
    #[inline]
    pub fn set(&mut self, i: usize, j: usize, v: f64) {
        if i < self.n && j < self.n && i + self.upper_bw >= j && i <= j + self.lower_bw {
            let idx = self.idx(i, j);
            self.data[idx] = v;
        }
    }

    #[cfg(test)]
    fn get(&self, i: usize, j: usize) -> f64 {
        if i < self.n && j < self.n && i + self.upper_bw >= j && i <= j + self.lower_bw {
            self.data[self.idx(i, j)]
        } else {
            0.0
        }
    }
}

/// 带形 LU 分解（无部分主元）：A = LU，乘数/上三角按列就地存储，并缓存对角倒数。
#[derive(Debug)]
pub struct BandedPlu {
    n: usize,
    lower_bw: usize,
    upper_bw: usize,
    data: Vec<f64>,
    inv_diag: Vec<f64>,
}

impl BandedPlu {
    /// 带形 LU 分解（官方 `BandedSystem::factorizeLU` 逻辑）。
    /// 生产路径用 [`Self::factorize_owned`]；借用版本留给测试。
    #[cfg(test)]
    pub fn factorize(a: &BandedMatrix) -> Result<Self> {
        Self::factor_in_place(a.n, a.lower_bw, a.upper_bw, a.data.clone())
    }

    /// 同一分解，但接管矩阵存储，省掉一次 `n×(带宽)` 的克隆。
    ///
    /// 调用方（`Minco`）每次时长变化都会新建带形矩阵，克隆纯属浪费。
    pub fn factorize_owned(a: BandedMatrix) -> Result<Self> {
        Self::factor_in_place(a.n, a.lower_bw, a.upper_bw, a.data)
    }

    fn factor_in_place(
        n: usize,
        lower_bw: usize,
        upper_bw: usize,
        mut data: Vec<f64>,
    ) -> Result<Self> {
        let mut inv_diag = vec![0.0; n];
        factor_data(n, lower_bw, upper_bw, &mut data, &mut inv_diag)?;
        Ok(Self {
            n,
            lower_bw,
            upper_bw,
            data,
            inv_diag,
        })
    }

    /// 在已有分解上重算，复用 `data` 与 `inv_diag` 缓冲；带形维度必须一致。
    pub fn refactorize(&mut self, a: &BandedMatrix) -> Result<()> {
        assert_eq!(self.n, a.n);
        assert_eq!(self.lower_bw, a.lower_bw);
        assert_eq!(self.upper_bw, a.upper_bw);
        self.data.copy_from_slice(&a.data);
        factor_data(
            self.n,
            self.lower_bw,
            self.upper_bw,
            &mut self.data,
            &mut self.inv_diag,
        )
    }

    /// 解 Ax = b（单列前代 Ly=b + 回代 Ux=y）。
    fn solve_into(&self, b: &mut [f64]) {
        let n = self.n;
        let lower_bw = self.lower_bw;
        let upper_bw = self.upper_bw;
        let width = lower_bw + upper_bw + 1;
        for j in 0..n {
            let bj = b[j];
            let i_len = lower_bw.min(n - 1 - j);
            let col = &self.data[j * width + upper_bw + 1..][..i_len];
            let dst = &mut b[j + 1..][..i_len];
            for (d, &l) in dst.iter_mut().zip(col) {
                *d -= l * bj;
            }
        }
        for j in (0..n).rev() {
            let bj = b[j] * self.inv_diag[j];
            b[j] = bj;
            let i_len = j.min(upper_bw);
            let col = &self.data[j * width + upper_bw - i_len..][..i_len];
            let dst = &mut b[j - i_len..j];
            for (d, &u) in dst.iter_mut().zip(col) {
                *d -= u * bj;
            }
        }
    }

    /// 同时解三列右端（MINCO 3D 轨迹），带形矩阵只读一遍。
    fn solve_3_into(&self, bx: &mut [f64], by: &mut [f64], bz: &mut [f64]) {
        let n = self.n;
        let lower_bw = self.lower_bw;
        let upper_bw = self.upper_bw;
        let width = lower_bw + upper_bw + 1;
        for j in 0..n {
            let xj = bx[j];
            let yj = by[j];
            let zj = bz[j];
            let i_len = lower_bw.min(n - 1 - j);
            let col = &self.data[j * width + upper_bw + 1..][..i_len];
            let dx = &mut bx[j + 1..][..i_len];
            let dy = &mut by[j + 1..][..i_len];
            let dz = &mut bz[j + 1..][..i_len];
            for k in 0..i_len {
                let l = col[k];
                dx[k] -= l * xj;
                dy[k] -= l * yj;
                dz[k] -= l * zj;
            }
        }
        for j in (0..n).rev() {
            let inv_d = self.inv_diag[j];
            let xj = bx[j] * inv_d;
            let yj = by[j] * inv_d;
            let zj = bz[j] * inv_d;
            bx[j] = xj;
            by[j] = yj;
            bz[j] = zj;
            let i_len = j.min(upper_bw);
            let col = &self.data[j * width + upper_bw - i_len..][..i_len];
            let dx = &mut bx[j - i_len..j];
            let dy = &mut by[j - i_len..j];
            let dz = &mut bz[j - i_len..j];
            for k in 0..i_len {
                let u = col[k];
                dx[k] -= u * xj;
                dy[k] -= u * yj;
                dz[k] -= u * zj;
            }
        }
    }

    /// 解 Aᵀx = b（单列：Uᵀy = b 再 Lᵀx = y，利用列连续存储做内积）。
    fn solve_transpose_into(&self, b: &mut [f64]) {
        let n = self.n;
        let lower_bw = self.lower_bw;
        let upper_bw = self.upper_bw;
        let width = lower_bw + upper_bw + 1;
        for j in 0..n {
            let i_len = j.min(upper_bw);
            let col = &self.data[j * width + upper_bw - i_len..][..i_len];
            let prev = &b[j - i_len..j];
            let mut sum = b[j];
            for (&u, &y) in col.iter().zip(prev) {
                sum -= u * y;
            }
            b[j] = sum * self.inv_diag[j];
        }
        for j in (0..n).rev() {
            let i_len = lower_bw.min(n - 1 - j);
            let col = &self.data[j * width + upper_bw + 1..][..i_len];
            let next = &b[j + 1..][..i_len];
            let mut sum = b[j];
            for (&l, &x) in col.iter().zip(next) {
                sum -= l * x;
            }
            b[j] = sum;
        }
    }

    /// 同时解三列伴随右端 Aᵀx = b，列连续访问且零浮点除法。
    fn solve_transpose_3_into(&self, bx: &mut [f64], by: &mut [f64], bz: &mut [f64]) {
        let n = self.n;
        let lower_bw = self.lower_bw;
        let upper_bw = self.upper_bw;
        let width = lower_bw + upper_bw + 1;
        for j in 0..n {
            let i_len = j.min(upper_bw);
            let col = &self.data[j * width + upper_bw - i_len..][..i_len];
            let px = &bx[j - i_len..j];
            let py = &by[j - i_len..j];
            let pz = &bz[j - i_len..j];
            let mut sx = bx[j];
            let mut sy = by[j];
            let mut sz = bz[j];
            for k in 0..i_len {
                let u = col[k];
                sx -= u * px[k];
                sy -= u * py[k];
                sz -= u * pz[k];
            }
            let inv_d = self.inv_diag[j];
            bx[j] = sx * inv_d;
            by[j] = sy * inv_d;
            bz[j] = sz * inv_d;
        }
        for j in (0..n).rev() {
            let i_len = lower_bw.min(n - 1 - j);
            let col = &self.data[j * width + upper_bw + 1..][..i_len];
            let nx = &bx[j + 1..][..i_len];
            let ny = &by[j + 1..][..i_len];
            let nz = &bz[j + 1..][..i_len];
            let mut sx = bx[j];
            let mut sy = by[j];
            let mut sz = bz[j];
            for k in 0..i_len {
                let l = col[k];
                sx -= l * nx[k];
                sy -= l * ny[k];
                sz -= l * nz[k];
            }
            bx[j] = sx;
            by[j] = sy;
            bz[j] = sz;
        }
    }
}

/// 带形 LU 分解主体：就地改写列连续 `data` 并填充 `inv_diag`。
fn factor_data(
    n: usize,
    lower_bw: usize,
    upper_bw: usize,
    data: &mut [f64],
    inv_diag: &mut [f64],
) -> Result<()> {
    let width = lower_bw + upper_bw + 1;
    for (k, inv_slot) in inv_diag.iter_mut().enumerate().take(n) {
        let col_k = k * width;
        let pivot = data[col_k + upper_bw];
        if pivot == 0.0 {
            return Err(Error::new(
                ErrorKind::Convergence,
                "banded matrix is singular",
            ));
        }
        let inv_pivot = 1.0 / pivot;
        *inv_slot = inv_pivot;
        if k + 1 == n {
            break;
        }
        let i_len = lower_bw.min(n - 1 - k);
        let l_start = col_k + upper_bw + 1;
        for v in &mut data[l_start..l_start + i_len] {
            *v *= inv_pivot;
        }
        let j_len = upper_bw.min(n - 1 - k);
        let (left, right) = data.split_at_mut((k + 1) * width);
        let l_col = &left[l_start..l_start + i_len];
        for dj in 1..=j_len {
            let col_j = &mut right[(dj - 1) * width..dj * width];
            let c_idx = upper_bw - dj;
            let c = col_j[c_idx];
            if c != 0.0 {
                let dst = &mut col_j[c_idx + 1..c_idx + 1 + i_len];
                for (d, &lik) in dst.iter_mut().zip(l_col) {
                    *d -= lik * c;
                }
            }
        }
    }

    Ok(())
}

/// 带形矩阵求解助手：构造 → 分解 → 求解多右端。
#[derive(Debug)]
pub struct BandedSolver {
    plu: BandedPlu,
}

impl BandedSolver {
    #[cfg(test)]
    pub fn new(a: &BandedMatrix) -> Result<Self> {
        Ok(Self {
            plu: BandedPlu::factorize(a)?,
        })
    }

    /// 接管矩阵存储的构造：`Minco` 的带形矩阵是一次性产物。
    pub fn new_owned(a: BandedMatrix) -> Result<Self> {
        Ok(Self {
            plu: BandedPlu::factorize_owned(a)?,
        })
    }

    /// 方阵维数（右端向量的行数）。
    #[must_use]
    pub fn rows(&self) -> usize {
        self.plu.n
    }

    /// 在已有分解上重算，复用分解缓冲。
    pub fn refactorize(&mut self, a: &BandedMatrix) -> Result<()> {
        self.plu.refactorize(a)
    }

    pub fn solve_in_place(&self, rhs: &mut DMatrix<f64>) {
        let n = self.plu.n;
        assert_eq!(rhs.nrows(), n);
        if rhs.ncols() == 3 {
            let slice = rhs.as_mut_slice();
            let (bx, rest) = slice.split_at_mut(n);
            let (by, bz) = rest.split_at_mut(n);
            self.plu.solve_3_into(bx, by, bz);
        } else {
            for mut col in rhs.column_iter_mut() {
                self.plu.solve_into(col.as_mut_slice());
            }
        }
    }

    #[cfg(test)]
    pub fn solve_transpose(&self, rhs: &DMatrix<f64>) -> DMatrix<f64> {
        let mut out = rhs.clone();
        self.solve_transpose_in_place(&mut out);
        out
    }

    /// 解 Aᵀx = b 就地；调用方自备缓冲，不覆盖入参。
    pub fn solve_transpose_in_place(&self, rhs: &mut DMatrix<f64>) {
        let n = self.plu.n;
        assert_eq!(rhs.nrows(), n);
        if rhs.ncols() == 3 {
            let slice = rhs.as_mut_slice();
            let (bx, rest) = slice.split_at_mut(n);
            let (by, bz) = rest.split_at_mut(n);
            self.plu.solve_transpose_3_into(bx, by, bz);
        } else {
            for mut col in rhs.column_iter_mut() {
                self.plu.solve_transpose_into(col.as_mut_slice());
            }
        }
    }
}

#[cfg(test)]
#[allow(clippy::float_cmp)]
mod tests {
    use super::*;

    fn random_banded(n: usize, kl: usize, ku: usize) -> BandedMatrix {
        let mut m = BandedMatrix::new(n, kl, ku);
        let mut seed = 42u64;
        let mut next = || {
            seed = seed
                .wrapping_mul(6_364_136_223_846_793_005)
                .wrapping_add(1_442_695_040_888_963_407);
            (seed >> 33) as f64 / (1u64 << 31) as f64 - 0.5
        };
        for i in 0..n {
            for j in i.saturating_sub(kl)..=(i + ku).min(n - 1) {
                let v = next();
                m.set(i, j, if i == j { v + 5.0 } else { v });
            }
        }
        m
    }

    fn to_dense(m: &BandedMatrix) -> DMatrix<f64> {
        DMatrix::from_fn(m.n, m.n, |i, j| m.get(i, j))
    }

    #[test]
    fn solve_matches_nalgebra() {
        for (n, kl, ku) in [(30, 8, 5), (20, 4, 2), (12, 3, 1)] {
            let banded = random_banded(n, kl, ku);
            let dense = to_dense(&banded);
            let solver = BandedSolver::new(&banded).unwrap();
            let rhs = DMatrix::from_fn(n, 3, |i, c| (i * 3 + c) as f64 * 0.1 + 1.0);
            let mut got = rhs.clone();
            solver.solve_in_place(&mut got);
            let expected = dense.clone().lu().solve(&rhs).unwrap();
            let err = (&got - &expected).abs().max();
            assert!(err < 1e-8, "n={n} err={err}");
            let got = solver.solve_transpose(&rhs);
            let expected = dense.transpose().lu().solve(&rhs).unwrap();
            let err = (&got - &expected).abs().max();
            assert!(err < 1e-8, "transpose n={n} err={err}");
        }
    }

    #[test]
    fn singular_matrix_reports_error() {
        let mut m = BandedMatrix::new(4, 1, 1);
        m.set(0, 0, 1.0);
        m.set(1, 1, 0.0);
        m.set(2, 2, 1.0);
        m.set(3, 3, 1.0);
        let r = BandedPlu::factorize(&m);
        assert!(r.is_err());
        assert_eq!(r.unwrap_err().kind(), ErrorKind::Convergence);
    }
}
