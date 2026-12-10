//! 最小 jerk 参数化使用五次多项式，段间位置、速度、加速度连续。
//! 系数与梯度映射对应 MINCO Theorem 2、Eq. 48–55；整体参数化见 [`crate`]。

use crate::banded::{BandedMatrix, BandedSolver};
use nalgebra::DMatrix;
use nalgebra::DVector;
use nalgebra::Vector3;
use std::sync::Arc;

pub type Point3 = nalgebra::Point3<f64>;

const POLY_DEGREE: usize = 5;
const COEFFS_PER_PIECE: usize = POLY_DEGREE + 1;

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum SolverOrder {
    MinimumJerk = 3,
}

#[derive(Debug, Clone, Copy)]
pub struct Endpoint {
    pub position: Vector3<f64>,
    pub velocity: Vector3<f64>,
    pub acceleration: Vector3<f64>,
}

#[derive(Debug, Clone)]
pub struct Minco {
    order: SolverOrder,
    pieces: usize,
    start: Endpoint,
    end: Endpoint,
    q: DMatrix<f64>,
    t: DVector<f64>,
    /// 不可变 LU 只依赖段时长；正向与伴随求解共用。
    solver: Arc<BandedSolver>,
    /// 带形系统的复用缓冲：时长变化时原地重填。
    banded: BandedMatrix,
}

#[derive(Debug)]
pub struct MincoBuilder {
    order: SolverOrder,
    start: Endpoint,
    end: Endpoint,
}

impl MincoBuilder {
    #[must_use]
    pub fn new(order: SolverOrder, start: Endpoint, end: Endpoint) -> Self {
        Self { order, start, end }
    }

    /// # Errors
    ///
    /// `InvalidArgument`：段数为零、中间点数不匹配或时长非正/非有限。
    /// `Convergence`：MINCO 系统奇异。
    pub fn build(self, waypoints: &[Point3], durations: &[f64]) -> firefly_error::Result<Minco> {
        let pieces = durations.len();
        let interior = waypoints.len();
        if pieces == 0 {
            return Err(firefly_error::Error::new(
                firefly_error::ErrorKind::InvalidArgument,
                "at least one piece is required",
            ));
        }
        if interior + 1 != pieces {
            return Err(firefly_error::Error::new(
                firefly_error::ErrorKind::InvalidArgument,
                "waypoint count must be piece count minus one",
            )
            .with_context("pieces", pieces)
            .with_context("waypoints", interior));
        }
        if durations.iter().any(|t| !t.is_finite() || *t <= 0.0) {
            return Err(firefly_error::Error::new(
                firefly_error::ErrorKind::InvalidArgument,
                "durations must be positive",
            ));
        }
        let q = DMatrix::from_fn(3, interior, |r, c| waypoints[c][r]);
        let t = DVector::from_fn(pieces, |r, _| durations[r]);
        let banded = Minco::build_banded(durations);
        let solver = Arc::new(BandedSolver::new_owned(banded.clone())?);
        Ok(Minco {
            order: self.order,
            pieces,
            start: self.start,
            end: self.end,
            q,
            t,
            solver,
            banded,
        })
    }
}

impl Minco {
    /// Closed-form single-piece minimum-jerk quintic trajectory (no banded LU).
    ///
    /// # Errors
    /// Rejects non-positive/non-finite durations or non-finite endpoints.
    pub fn single_piece(
        start: Endpoint,
        end: Endpoint,
        duration: f64,
    ) -> firefly_error::Result<Trajectory> {
        if !duration.is_finite() || duration <= 0.0 {
            return Err(firefly_error::Error::new(
                firefly_error::ErrorKind::InvalidArgument,
                "durations must be positive",
            ));
        }
        let t = duration;
        let t2 = t * t;
        let inv_t = 1.0 / t;
        let inv_t2 = inv_t * inv_t;
        let inv_t3 = inv_t2 * inv_t;
        let inv_t4 = inv_t2 * inv_t2;
        let inv_t5 = inv_t4 * inv_t;
        let mut coefficients = DMatrix::zeros(COEFFS_PER_PIECE, 3);
        let c = coefficients.as_mut_slice();
        for dim in 0..3 {
            let p0 = start.position[dim];
            let v0 = start.velocity[dim];
            let a0 = start.acceleration[dim];
            let p1 = end.position[dim];
            let v1 = end.velocity[dim];
            let a1 = end.acceleration[dim];
            let c2 = 0.5 * a0;
            let dx = p1 - p0 - v0 * t - c2 * t2;
            let dv_t = (v1 - v0 - a0 * t) * t;
            let da_t2 = (a1 - a0) * t2;
            let col = &mut c[dim * 6..dim * 6 + 6];
            col[0] = p0;
            col[1] = v0;
            col[2] = c2;
            col[3] = (10.0 * dx - 4.0 * dv_t + 0.5 * da_t2) * inv_t3;
            col[4] = (-15.0 * dx + 7.0 * dv_t - da_t2) * inv_t4;
            col[5] = (6.0 * dx - 3.0 * dv_t + 0.5 * da_t2) * inv_t5;
        }
        Trajectory::from_coefficients(coefficients, DVector::from_element(1, duration))
    }

    /// 更新固定段数的参数；只有时长变化才重新组装、分解系统。
    /// 失败保留完整的原参数及 LU。
    /// # Errors
    /// `InvalidArgument`：点数/段数不匹配或时长非正/非有限。
    /// `Convergence`：MINCO 系统奇异。
    pub fn update(
        &mut self,
        start: Endpoint,
        end: Endpoint,
        waypoints: &[Point3],
        durations: &[f64],
    ) -> firefly_error::Result<()> {
        if durations.len() != self.pieces
            || waypoints.len() + 1 != self.pieces
            || durations.iter().any(|t| !t.is_finite() || *t <= 0.0)
        {
            return Err(firefly_error::Error::new(
                firefly_error::ErrorKind::InvalidArgument,
                "MINCO update requires matching piece count and positive finite durations",
            ));
        }
        if durations != self.t.as_slice() {
            self.banded.reset(COEFFS_PER_PIECE * self.pieces, 6, 6);
            Self::fill_banded(&mut self.banded, durations);
            if let Some(solver) = Arc::get_mut(&mut self.solver) {
                if let Err(error) = solver.refactorize(&self.banded) {
                    // 失败时分解缓冲可能已被部分改写，而 `self.t` 仍是旧值；
                    // 用旧时长重建分解，保持对象可用后再返回错误。
                    self.banded.reset(COEFFS_PER_PIECE * self.pieces, 6, 6);
                    Self::fill_banded(&mut self.banded, self.t.as_slice());
                    let _ = solver.refactorize(&self.banded);
                    return Err(error);
                }
            } else {
                self.solver = Arc::new(BandedSolver::new_owned(self.banded.clone())?);
            }
            self.t.as_mut_slice().copy_from_slice(durations);
        }
        self.start = start;
        self.end = end;
        for (i, point) in waypoints.iter().enumerate() {
            self.q.set_column(i, &point.coords);
        }
        Ok(())
    }

    #[must_use]
    pub fn order(&self) -> SolverOrder {
        self.order
    }

    #[must_use]
    pub fn start(&self) -> Endpoint {
        self.start
    }

    #[must_use]
    pub fn end(&self) -> Endpoint {
        self.end
    }

    #[must_use]
    pub fn pieces(&self) -> usize {
        self.pieces
    }

    #[must_use]
    pub fn duration(&self) -> f64 {
        self.t.sum()
    }

    #[must_use]
    pub fn piece_duration(&self, i: usize) -> f64 {
        self.t[i]
    }

    /// # Errors
    ///
    /// `OutOfRange`：索引超出中间点范围。
    pub fn waypoint(&self, i: usize) -> firefly_error::Result<Point3> {
        if i >= self.pieces - 1 {
            return Err(firefly_error::Error::new(
                firefly_error::ErrorKind::OutOfRange,
                "waypoint index out of range",
            )
            .with_context("index", i)
            .with_context("count", self.pieces - 1));
        }
        Ok(Point3::new(self.q[(0, i)], self.q[(1, i)], self.q[(2, i)]))
    }

    pub fn waypoints(&self) -> impl Iterator<Item = Point3> + '_ {
        (0..self.pieces - 1).map(|i| Point3::new(self.q[(0, i)], self.q[(1, i)], self.q[(2, i)]))
    }

    #[fastrace::trace]
    /// # Errors
    ///
    /// 系统矩阵的奇异性在构建或更新时检查，此处使用已验证的 LU。
    pub fn solve(&self) -> firefly_error::Result<Trajectory> {
        let mut out = Trajectory {
            coefficients: DMatrix::zeros(COEFFS_PER_PIECE * self.pieces, 3),
            durations: self.t.clone(),
        };
        self.solve_into(&mut out)?;
        Ok(out)
    }

    /// 就地求解到已有 `Trajectory`：复用系数与时长缓冲。
    ///
    /// 一次优化内段数不变，形状稳定；形状不符时按需重建。
    ///
    /// # Errors
    ///
    /// 系统矩阵的奇异性在构建或更新时检查。
    pub fn solve_into(&self, out: &mut Trajectory) -> firefly_error::Result<()> {
        let n = COEFFS_PER_PIECE * self.pieces;
        if out.coefficients.shape() == (n, 3) {
            out.coefficients.fill(0.0);
        } else {
            out.coefficients = DMatrix::zeros(n, 3);
        }
        if out.durations.len() == self.pieces {
            out.durations.copy_from(&self.t);
        } else {
            out.durations = self.t.clone();
        }
        self.build_rhs_into(&mut out.coefficients);
        self.solver.solve_in_place(&mut out.coefficients);
        Ok(())
    }

    /// 从目标对 (c, T) 的偏导传播到对 (q, T) 的偏导。
    /// `d_f_d_c`: 6M × 3，`d_f_d_t`: M。
    /// 返回 (`d_f_d_q`: 3 × (M−1), `d_f_d_t`: M)。
    #[fastrace::trace]
    /// # Errors
    ///
    /// 系统矩阵的奇异性在构建或更新时检查，此处使用已验证的 LU。
    pub fn propagate_gradient(
        &self,
        trajectory: &Trajectory,
        d_f_d_c: &DMatrix<f64>,
        d_f_d_t: &DVector<f64>,
    ) -> firefly_error::Result<(DMatrix<f64>, DVector<f64>)> {
        let mut g = DMatrix::zeros(self.solver.rows(), 3);
        let mut d_f_d_q = DMatrix::zeros(3, self.pieces - 1);
        let mut d_f_d_t_out = d_f_d_t.clone();
        self.propagate_gradient_into(
            trajectory,
            d_f_d_c,
            d_f_d_t,
            &mut g,
            &mut d_f_d_q,
            &mut d_f_d_t_out,
        )?;
        Ok((d_f_d_q, d_f_d_t_out))
    }

    /// 就地版本：`g`/`d_f_d_q`/`d_f_d_t_out` 由调用方复用，避免每个 LBFGS
    /// 迭代重新分配 `6M×3` 的转置解与两块输出。
    ///
    /// # Errors
    ///
    /// 系统矩阵的奇异性在构建或更新时检查，此处使用已验证的 LU。
    pub fn propagate_gradient_into(
        &self,
        trajectory: &Trajectory,
        d_f_d_c: &DMatrix<f64>,
        d_f_d_t: &DVector<f64>,
        g: &mut DMatrix<f64>,
        d_f_d_q: &mut DMatrix<f64>,
        d_f_d_t_out: &mut DVector<f64>,
    ) -> firefly_error::Result<()> {
        g.copy_from(d_f_d_c);
        self.solver.solve_transpose_in_place(g);

        if d_f_d_q.shape() == (3, self.pieces - 1) {
            d_f_d_q.fill(0.0);
        } else {
            *d_f_d_q = DMatrix::zeros(3, self.pieces - 1);
        }
        for i in 0..self.pieces - 1 {
            // 官方布局：qᵢ 在 b 的第 6i+5 行（位置约束行）
            let row = 6 * i + 5;
            for dim in 0..3 {
                d_f_d_q[(dim, i)] = g[(row, dim)];
            }
        }

        d_f_d_t_out.copy_from(d_f_d_t);
        for i in 0..self.pieces {
            let w = self.dm_dt_c(i, &trajectory.coefficients);
            for dim in 0..3 {
                let mut dot = 0.0;
                let first_row = if i + 1 < self.pieces {
                    6 * i + 3
                } else {
                    6 * self.pieces - 3
                };
                let rows = if i + 1 < self.pieces { 6 } else { 3 };
                for r in 0..rows {
                    dot += g[(first_row + r, dim)] * w[r][dim];
                }
                d_f_d_t_out[i] -= dot;
            }
        }
        Ok(())
    }

    /// ∂M/∂Tᵢ · c 的非零块：中间段六行，末段三行。
    fn dm_dt_c(&self, piece: usize, coeffs: &DMatrix<f64>) -> [[f64; 3]; 6] {
        let mut out = [[0.0; 3]; 6];
        let ti = self.t[piece];
        let t2 = ti * ti;
        let base = 6 * piece;
        let interior = piece + 1 < self.pieces;
        let nrows = coeffs.nrows();
        let data = coeffs.as_slice();
        for dim in 0..3 {
            let col = &data[dim * nrows + base..][..6];
            let c1 = col[1];
            let c2 = col[2];
            let c3 = col[3];
            let c4 = col[4];
            let c5 = col[5];
            let vel = c1 + ti * (2.0 * c2 + ti * (3.0 * c3 + ti * (4.0 * c4 + ti * 5.0 * c5)));
            let acc = 2.0 * c2 + ti * (6.0 * c3 + ti * (12.0 * c4 + ti * 20.0 * c5));
            let jerk = 6.0 * c3 + 24.0 * ti * c4 + 60.0 * t2 * c5;
            if interior {
                let snap = 24.0 * c4 + 120.0 * ti * c5;
                let crackle = 120.0 * c5;
                out[0][dim] = snap;
                out[1][dim] = crackle;
                out[2][dim] = vel;
                out[3][dim] = vel;
                out[4][dim] = acc;
                out[5][dim] = jerk;
            } else {
                out[0][dim] = vel;
                out[1][dim] = acc;
                out[2][dim] = jerk;
            }
        }
        out
    }

    /// 构造带形系统矩阵（官方 EGO-Planner-v2 `MinJerkOpt` 布局）。
    ///
    /// 行序：起点 PVA / 中间块 {jerk 连续, snap 连续, 位置, 位置连续,
    /// 速度连续, 加速度连续} / 终点 PVA。带宽 (6, 6)，
    /// 对角全非零 → 无主元带形 LU 稳定（官方注释：NO PIVOT for efficiency）。
    fn build_banded(durations: &[f64]) -> BandedMatrix {
        let mut m = BandedMatrix::new(COEFFS_PER_PIECE * durations.len(), 6, 6);
        Self::fill_banded(&mut m, durations);
        m
    }

    fn fill_banded(m: &mut BandedMatrix, durations: &[f64]) {
        let pieces = durations.len();
        let n = COEFFS_PER_PIECE * pieces;

        m.set(0, 0, 1.0);
        m.set(1, 1, 1.0);
        m.set(2, 2, 2.0);

        for (i, &t) in durations.iter().take(pieces - 1).enumerate() {
            let row = 6 * i + 3;
            let t2 = t * t;
            let t3 = t2 * t;
            let t4 = t3 * t;
            let t5 = t4 * t;
            // jerk 连续：p'''_i(T) − p'''_{i+1}(0) = 0
            m.set(row, row, 6.0);
            m.set(row, row + 1, 24.0 * t);
            m.set(row, row + 2, 60.0 * t2);
            m.set(row, row + 6, -6.0);
            // snap 连续：p⁗_i(T) − p⁗_{i+1}(0) = 0
            m.set(row + 1, row + 1, 24.0);
            m.set(row + 1, row + 2, 120.0 * t);
            m.set(row + 1, row + 7, -24.0);
            // 位置：p_i(T) = q_i（b 侧填 q）
            m.set(row + 2, row - 3, 1.0);
            m.set(row + 2, row - 2, t);
            m.set(row + 2, row - 1, t2);
            m.set(row + 2, row, t3);
            m.set(row + 2, row + 1, t4);
            m.set(row + 2, row + 2, t5);
            // 位置连续：p_i(T) − p_{i+1}(0) = 0
            m.set(row + 3, row - 3, 1.0);
            m.set(row + 3, row - 2, t);
            m.set(row + 3, row - 1, t2);
            m.set(row + 3, row, t3);
            m.set(row + 3, row + 1, t4);
            m.set(row + 3, row + 2, t5);
            m.set(row + 3, row + 3, -1.0);
            // 速度连续：ṗ_i(T) − ṗ_{i+1}(0) = 0
            m.set(row + 4, row - 2, 1.0);
            m.set(row + 4, row - 1, 2.0 * t);
            m.set(row + 4, row, 3.0 * t2);
            m.set(row + 4, row + 1, 4.0 * t3);
            m.set(row + 4, row + 2, 5.0 * t4);
            m.set(row + 4, row + 4, -1.0);
            // 加速度连续：p̈_i(T) − p̈_{i+1}(0) = 0
            m.set(row + 5, row - 1, 2.0);
            m.set(row + 5, row, 6.0 * t);
            m.set(row + 5, row + 1, 12.0 * t2);
            m.set(row + 5, row + 2, 20.0 * t3);
            m.set(row + 5, row + 5, -2.0);
        }

        let t = durations[pieces - 1];
        let t2 = t * t;
        let t3 = t2 * t;
        let t4 = t3 * t;
        let t5 = t4 * t;
        let base = 6 * (pieces - 1);
        m.set(n - 3, base, 1.0);
        m.set(n - 3, base + 1, t);
        m.set(n - 3, base + 2, t2);
        m.set(n - 3, base + 3, t3);
        m.set(n - 3, base + 4, t4);
        m.set(n - 3, base + 5, t5);
        m.set(n - 2, base + 1, 1.0);
        m.set(n - 2, base + 2, 2.0 * t);
        m.set(n - 2, base + 3, 3.0 * t2);
        m.set(n - 2, base + 4, 4.0 * t3);
        m.set(n - 2, base + 5, 5.0 * t4);
        m.set(n - 1, base + 2, 2.0);
        m.set(n - 1, base + 3, 6.0 * t);
        m.set(n - 1, base + 4, 12.0 * t2);
        m.set(n - 1, base + 5, 20.0 * t3);
    }

    fn build_rhs_into(&self, b: &mut DMatrix<f64>) {
        let n = COEFFS_PER_PIECE * self.pieces;
        for (k, state) in [
            self.start.position,
            self.start.velocity,
            self.start.acceleration,
        ]
        .into_iter()
        .enumerate()
        {
            for dim in 0..3 {
                b[(k, dim)] = state[dim];
            }
        }
        for i in 1..self.pieces {
            let row = 6 * (i - 1) + 5;
            for dim in 0..3 {
                b[(row, dim)] = self.q[(dim, i - 1)];
            }
        }
        for (k, state) in [self.end.position, self.end.velocity, self.end.acceleration]
            .into_iter()
            .enumerate()
        {
            for dim in 0..3 {
                b[(n - 3 + k, dim)] = state[dim];
            }
        }
    }
}

#[derive(Debug, Clone)]
pub struct Trajectory {
    coefficients: DMatrix<f64>,
    durations: DVector<f64>,
}

#[derive(Debug, Clone, Copy)]
pub struct Sample {
    pub position: Vector3<f64>,
    pub velocity: Vector3<f64>,
    pub acceleration: Vector3<f64>,
    pub jerk: Vector3<f64>,
    pub snap: Vector3<f64>,
}

impl Trajectory {
    /// 从分段五次多项式构造轨迹，系数按段、升幂排列，三列对应 xyz。
    /// # Errors
    /// 段数、系数维度、有限性或正时长不满足时拒绝。
    pub fn from_coefficients(
        coefficients: DMatrix<f64>,
        durations: DVector<f64>,
    ) -> firefly_error::Result<Self> {
        if durations.is_empty()
            || coefficients.nrows() != 6 * durations.len()
            || coefficients.ncols() != 3
            || !coefficients.iter().all(|v| v.is_finite())
            || !durations.iter().all(|v| v.is_finite() && *v > 0.)
        {
            return Err(firefly_error::Error::new(
                firefly_error::ErrorKind::InvalidArgument,
                "invalid polynomial trajectory",
            ));
        }
        Ok(Self {
            coefficients,
            durations,
        })
    }

    #[must_use]
    pub fn pieces(&self) -> usize {
        self.durations.len()
    }

    #[must_use]
    pub fn coefficients(&self) -> &DMatrix<f64> {
        &self.coefficients
    }

    pub fn coefficients_mut(&mut self) -> &mut DMatrix<f64> {
        &mut self.coefficients
    }

    #[must_use]
    pub fn durations(&self) -> &DVector<f64> {
        &self.durations
    }

    pub fn durations_mut(&mut self) -> &mut DVector<f64> {
        &mut self.durations
    }

    #[must_use]
    pub fn duration(&self) -> f64 {
        self.durations.sum()
    }

    /// 全局时刻采样。注意：段边界时刻（tau ∈ {0, 1}）的归属有歧义，
    /// jerk 在 waypoint 处不连续时取到相邻段的单侧极限；
    /// 需要固定段归属的逐段采样（如梯度累加）必须用 [`Self::eval_piece`]。
    #[must_use]
    pub fn eval(&self, time: f64) -> Sample {
        let mut t = time;
        let mut piece = 0usize;
        for i in 0..self.durations.len() {
            if t < self.durations[i] || i == self.durations.len() - 1 {
                piece = i;
                break;
            }
            t -= self.durations[i];
        }
        self.eval_piece(piece, t)
    }

    /// 指定段的局部时刻位置采样（Horner 展开，跳过高阶导数计算）。
    #[inline]
    #[must_use]
    pub fn eval_piece_position(&self, piece: usize, t_local: f64) -> Vector3<f64> {
        let nrows = self.coefficients.nrows();
        let data = self.coefficients.as_slice();
        let base = piece * COEFFS_PER_PIECE;
        let eval_axis = |dim: usize| {
            let c = &data[dim * nrows + base..][..6];
            c[0] + t_local
                * (c[1] + t_local * (c[2] + t_local * (c[3] + t_local * (c[4] + t_local * c[5]))))
        };
        Vector3::new(eval_axis(0), eval_axis(1), eval_axis(2))
    }

    /// 指定段的局部时刻位置/速度/加速度/加加速度采样（不计算 snap）。
    #[inline]
    #[must_use]
    pub fn eval_piece_pvaj(
        &self,
        piece: usize,
        t_local: f64,
    ) -> (Vector3<f64>, Vector3<f64>, Vector3<f64>, Vector3<f64>) {
        let t = t_local;
        let t2 = t * t;
        let nrows = self.coefficients.nrows();
        let data = self.coefficients.as_slice();
        let base = piece * COEFFS_PER_PIECE;
        let mut pos = Vector3::zeros();
        let mut vel = Vector3::zeros();
        let mut acc = Vector3::zeros();
        let mut jerk = Vector3::zeros();
        for dim in 0..3 {
            let c = &data[dim * nrows + base..][..6];
            let (c0, c1, c2, c3, c4, c5) = (c[0], c[1], c[2], c[3], c[4], c[5]);
            pos[dim] = c0 + t * (c1 + t * (c2 + t * (c3 + t * (c4 + t * c5))));
            vel[dim] = c1 + t * (2.0 * c2 + t * (3.0 * c3 + t * (4.0 * c4 + t * 5.0 * c5)));
            acc[dim] = 2.0 * c2 + t * (6.0 * c3 + t * (12.0 * c4 + t * 20.0 * c5));
            jerk[dim] = 6.0 * c3 + 24.0 * t * c4 + 60.0 * t2 * c5;
        }
        (pos, vel, acc, jerk)
    }

    /// 指定段的局部时刻采样（`t_local` ∈ [0, `piece_duration(piece)`]）。
    /// 逐段采样必须用此方法而非 [`Self::eval`]：边界时刻经全局时间搜索
    /// 定位分段时有归属歧义，而梯度累加按 (piece, `beta(t_local)`) 归因，
    /// 两端约定必须一致。
    #[inline]
    #[must_use]
    pub fn eval_piece(&self, piece: usize, t_local: f64) -> Sample {
        let t = t_local;
        let t2 = t * t;
        let nrows = self.coefficients.nrows();
        let data = self.coefficients.as_slice();
        let base = piece * COEFFS_PER_PIECE;
        let mut position = Vector3::zeros();
        let mut velocity = Vector3::zeros();
        let mut acceleration = Vector3::zeros();
        let mut jerk = Vector3::zeros();
        let mut snap = Vector3::zeros();
        for dim in 0..3 {
            let c = &data[dim * nrows + base..][..6];
            let (c0, c1, c2, c3, c4, c5) = (c[0], c[1], c[2], c[3], c[4], c[5]);
            position[dim] = c0 + t * (c1 + t * (c2 + t * (c3 + t * (c4 + t * c5))));
            velocity[dim] = c1 + t * (2.0 * c2 + t * (3.0 * c3 + t * (4.0 * c4 + t * 5.0 * c5)));
            acceleration[dim] = 2.0 * c2 + t * (6.0 * c3 + t * (12.0 * c4 + t * 20.0 * c5));
            jerk[dim] = 6.0 * c3 + 24.0 * t * c4 + 60.0 * t2 * c5;
            snap[dim] = 24.0 * c4 + 120.0 * t * c5;
        }
        Sample {
            position,
            velocity,
            acceleration,
            jerk,
            snap,
        }
    }
}

#[cfg(test)]
#[allow(clippy::float_cmp)]
mod tests {
    use super::*;

    fn endpoint(p: [f64; 3], v: [f64; 3], a: [f64; 3]) -> Endpoint {
        Endpoint {
            position: Vector3::new(p[0], p[1], p[2]),
            velocity: Vector3::new(v[0], v[1], v[2]),
            acceleration: Vector3::new(a[0], a[1], a[2]),
        }
    }

    fn sample() -> Minco {
        let start = endpoint([0.0, 0.0, 0.0], [0.0, 0.0, 0.0], [0.0, 0.0, 0.0]);
        let end = endpoint([2.0, 0.0, 0.0], [0.0, 0.0, 0.0], [0.0, 0.0, 0.0]);
        MincoBuilder::new(SolverOrder::MinimumJerk, start, end)
            .build(&[Point3::new(1.0, 0.0, 0.0)], &[1.0, 1.0])
            .unwrap()
    }

    #[test]
    fn builder_rejects_invalid_inputs() {
        let start = endpoint([0.0; 3], [0.0; 3], [0.0; 3]);
        let end = endpoint([1.0; 3], [0.0; 3], [0.0; 3]);
        let b = || MincoBuilder::new(SolverOrder::MinimumJerk, start, end);
        let r = b().build(
            &[Point3::new(1.0, 0.0, 0.0), Point3::new(2.0, 0.0, 0.0)],
            &[1.0, 1.0],
        );
        assert_eq!(
            r.unwrap_err().kind(),
            firefly_error::ErrorKind::InvalidArgument
        );
        let r = b().build(&[Point3::origin()], &[0.0]);
        assert_eq!(
            r.unwrap_err().kind(),
            firefly_error::ErrorKind::InvalidArgument
        );
        let r = b().build(&[], &[]);
        assert_eq!(
            r.unwrap_err().kind(),
            firefly_error::ErrorKind::InvalidArgument
        );
        let m = sample();
        assert_eq!(
            m.waypoint(1).unwrap_err().kind(),
            firefly_error::ErrorKind::OutOfRange
        );
    }

    #[test]
    fn trajectory_satisfies_constraints() {
        let m = sample();
        let traj = m.solve().unwrap();
        let s0 = traj.eval(0.0);
        assert!((s0.position - m.start.position).norm() < 1e-9);
        assert!((s0.velocity - m.start.velocity).norm() < 1e-9);
        assert!((s0.acceleration - m.start.acceleration).norm() < 1e-9);
        let sf = traj.eval(traj.duration());
        assert!((sf.position - m.end.position).norm() < 1e-9);
        assert!((sf.velocity - m.end.velocity).norm() < 1e-9);
        assert!((sf.acceleration - m.end.acceleration).norm() < 1e-9);
        let s = traj.eval(1.0);
        assert!((s.position - Vector3::new(1.0, 0.0, 0.0)).norm() < 1e-9);
        let t = m.piece_duration(0);
        let left = traj.eval(t - 1e-8);
        let right = traj.eval(t + 1e-8);
        assert!((left.position - right.position).norm() < 1e-6);
        assert!((left.velocity - right.velocity).norm() < 1e-6);
        assert!((left.acceleration - right.acceleration).norm() < 1e-6);
    }

    #[test]
    fn lu_reuse_and_parameter_updates_preserve_constraints() {
        let mut minco = sample();
        let original_lu = Arc::clone(&minco.solver);
        let start = endpoint([0.2, -0.3, 0.4], [0.1, 0.2, -0.1], [0.03, 0.02, 0.01]);
        let end = endpoint([3.0, 0.5, 0.8], [-0.2, 0.1, 0.3], [0.01, -0.03, 0.02]);
        let waypoint = Point3::new(1.2, 0.6, -0.2);
        for durations in [[1.0, 1.0], [0.8, 1.4]] {
            minco.update(start, end, &[waypoint], &durations).unwrap();
            assert_eq!(
                Arc::ptr_eq(&original_lu, &minco.solver),
                durations == [1.0, 1.0]
            );
            let trajectory = minco.solve().unwrap();
            let lu = Arc::clone(&minco.solver);
            minco
                .propagate_gradient(&trajectory, &DMatrix::zeros(12, 3), &DVector::zeros(2))
                .unwrap();
            assert!(Arc::ptr_eq(&lu, &minco.solver));
            for (sample, expected) in [
                (trajectory.eval(0.0), start),
                (trajectory.eval(trajectory.duration()), end),
            ] {
                assert!((sample.position - expected.position).norm() < 1e-9);
                assert!((sample.velocity - expected.velocity).norm() < 1e-9);
                assert!((sample.acceleration - expected.acceleration).norm() < 1e-9);
            }
            assert!(
                (trajectory.eval_piece(0, durations[0]).position - waypoint.coords).norm() < 1e-9
            );
            let left = trajectory.eval_piece(0, durations[0]);
            let right = trajectory.eval_piece(1, 0.0);
            assert!((left.position - right.position).norm() < 1e-9);
            assert!((left.velocity - right.velocity).norm() < 1e-9);
            assert!((left.acceleration - right.acceleration).norm() < 1e-9);
            let before = trajectory.coefficients.clone();
            for invalid in [[0.0, 1.0], [f64::NAN, 1.0], [1.0, f64::INFINITY]] {
                assert!(
                    minco
                        .update(minco.start, minco.end, &[Point3::origin()], &invalid)
                        .is_err()
                );
                assert!(Arc::ptr_eq(&lu, &minco.solver));
                assert_eq!(minco.solve().unwrap().coefficients, before);
            }
        }
    }

    #[test]
    fn updated_multi_piece_gradient_matches_all_axis_differences() {
        let start = endpoint([0.2, -0.3, 0.4], [0.1, 0.2, -0.1], [0.03, 0.02, 0.01]);
        let end = endpoint([3.0, 0.5, 0.8], [-0.2, 0.1, 0.3], [0.01, -0.03, 0.02]);
        let mut q = [Point3::new(1.0, 0.4, 0.2), Point3::new(2.0, -0.2, 0.9)];
        let mut t = [0.8, 1.2, 1.4];
        let mut minco = MincoBuilder::new(SolverOrder::MinimumJerk, start, end)
            .build(&q, &t)
            .unwrap();
        let dc = DMatrix::from_fn(18, 3, |r, c| ((r * 3 + c) as f64).sin() * 0.1);
        let explicit_dt = DVector::from_vec(vec![0.05, 0.1, -0.03]);
        let loss = |q: &[Point3], t: &[f64]| {
            let trajectory = MincoBuilder::new(SolverOrder::MinimumJerk, start, end)
                .build(q, t)
                .unwrap()
                .solve()
                .unwrap();
            dc.component_mul(trajectory.coefficients()).sum()
                + explicit_dt.dot(trajectory.durations())
        };
        for change in 0..3 {
            if change == 1 {
                q[1].y += 0.3;
            }
            if change == 2 {
                t[0] += 0.2;
            }
            minco.update(start, end, &q, &t).unwrap();
            let trajectory = minco.solve().unwrap();
            let (dq, dt) = minco
                .propagate_gradient(&trajectory, &dc, &explicit_dt)
                .unwrap();
            let h = 1e-6;
            for i in 0..2 {
                for dim in 0..3 {
                    let mut plus = q;
                    let mut minus = q;
                    plus[i][dim] += h;
                    minus[i][dim] -= h;
                    let numeric = (loss(&plus, &t) - loss(&minus, &t)) / (2.0 * h);
                    assert!(
                        (numeric - dq[(dim, i)]).abs() < 1e-5,
                        "q[{i},{dim}] {numeric} vs {}",
                        dq[(dim, i)]
                    );
                }
            }
            for i in 0..3 {
                let mut plus = t;
                let mut minus = t;
                plus[i] += h;
                minus[i] -= h;
                let numeric = (loss(&q, &plus) - loss(&q, &minus)) / (2.0 * h);
                assert!(
                    (numeric - dt[i]).abs() < 1e-5,
                    "t[{i}] {numeric} vs {}",
                    dt[i]
                );
            }
        }
    }

    #[test]
    fn gradient_matches_numerical() {
        let m = sample();
        let traj = m.solve().unwrap();

        let d_f_d_c = DMatrix::from_fn(12, 3, |r, c| {
            let v = (r * 3 + c) as f64;
            v.sin() * 0.1
        });
        let d_f_d_t = DVector::from_fn(2, |r, _| 0.05 * (r + 1) as f64);

        let (dq, dt) = m.propagate_gradient(&traj, &d_f_d_c, &d_f_d_t).unwrap();
        let f = |q: &[f64; 3], t: &[f64; 2]| -> f64 {
            let start = m.start;
            let end = m.end;
            let qp = [Point3::new(q[0], q[1], q[2])];
            let mm = MincoBuilder::new(SolverOrder::MinimumJerk, start, end)
                .build(&qp, t)
                .unwrap();
            let tr = mm.solve().unwrap();
            let mut total = 0.0;
            for r in 0..12 {
                for c in 0..3 {
                    total += d_f_d_c[(r, c)] * tr.coefficients[(r, c)];
                }
            }
            for r in 0..2 {
                total += d_f_d_t[r] * tr.durations[r];
            }
            total
        };

        let q0 = [1.0, 0.0, 0.0];
        let t0 = [1.0, 1.0];
        let h = 1e-6;
        for (i, dq_i) in dq.column_iter().enumerate() {
            let mut qp = q0;
            qp[i] += h;
            let fwd = f(&qp, &t0);
            qp[i] -= 2.0 * h;
            let bwd = f(&qp, &t0);
            let numeric = (fwd - bwd) / (2.0 * h);
            assert!(
                (numeric - dq_i[0]).abs() < 1e-4,
                "dq[{i}] analytic={} numeric={numeric}",
                dq_i[0]
            );
        }
        for (i, dt_i) in dt.iter().enumerate() {
            let mut tp = t0;
            tp[i] += h;
            let fwd = f(&q0, &tp);
            tp[i] -= 2.0 * h;
            let bwd = f(&q0, &tp);
            let numeric = (fwd - bwd) / (2.0 * h);
            assert!(
                (numeric - dt_i).abs() < 1e-4,
                "dt[{i}] analytic={dt_i} numeric={numeric}"
            );
        }
    }

    #[test]
    fn single_piece_matches_closed_form_minimum_jerk() {
        // 单段最小 jerk 闭式解（由边界方程组直接推导）：
        // p(t) = p0 + v0 t + a0 t²/2 + c3 t³ + c4 t⁴ + c5 t⁵
        // c3 = (20Δp − (8vf+12v0)T + (af−3a0)T²) / (2T³)
        // c4 = (−15Δp + (7vf+8v0)T + (−af+1.5a0)T²) / T⁴
        // c5 = (12Δp − (6vf+6v0)T + (af−a0)T²) / (2T⁵)，Δp = pf−p0
        let p0 = Vector3::new(0.0, 1.0, 2.0);
        let v0 = Vector3::new(1.0, -0.5, 0.2);
        let a0 = Vector3::new(0.1, 0.3, -0.2);
        let pf = Vector3::new(3.0, 2.0, 1.0);
        let vf = Vector3::new(0.0, 0.5, -0.3);
        let af = Vector3::new(-0.2, 0.1, 0.4);
        let t = 2.5;

        let start = Endpoint {
            position: p0,
            velocity: v0,
            acceleration: a0,
        };
        let end = Endpoint {
            position: pf,
            velocity: vf,
            acceleration: af,
        };
        let m = MincoBuilder::new(SolverOrder::MinimumJerk, start, end)
            .build(&[], &[t])
            .unwrap();
        let traj = m.solve().unwrap();

        let t2 = t * t;
        let t3 = t2 * t;
        let t4 = t3 * t;
        let t5 = t4 * t;
        for dim in 0..3 {
            let (d0, d1, d2) = (p0[dim], v0[dim], a0[dim]);
            let (df, df1, df2) = (pf[dim], vf[dim], af[dim]);
            let dp = df - d0;
            let c3 = (20.0 * dp - (8.0 * df1 + 12.0 * d1) * t + (df2 - 3.0 * d2) * t2) / (2.0 * t3);
            let c4 = (-15.0 * dp + (7.0 * df1 + 8.0 * d1) * t + (-df2 + 1.5 * d2) * t2) / t4;
            let c5 = (12.0 * dp - (6.0 * df1 + 6.0 * d1) * t + (df2 - d2) * t2) / (2.0 * t5);
            let got = traj.coefficients.column(dim);
            assert!((got[3] - c3).abs() < 1e-9, "c3[{dim}] {} vs {c3}", got[3]);
            assert!((got[4] - c4).abs() < 1e-9, "c4[{dim}] {} vs {c4}", got[4]);
            assert!((got[5] - c5).abs() < 1e-9, "c5[{dim}] {} vs {c5}", got[5]);
        }
    }
}
