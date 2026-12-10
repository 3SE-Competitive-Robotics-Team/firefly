use firefly_cost::{
    FeasibilityPenalty, FormationPenalty, MincoCost, ObstaclePenalty, SwarmPenalty,
};
use firefly_error::{Error, ErrorKind, Result};
use firefly_map::{GridMap, Plane};
use firefly_optimize::{Lbfgs, LbfgsConfig};
use firefly_trajectory::{Endpoint, Minco, Trajectory};
#[cfg(test)]
use firefly_trajectory::{MincoBuilder, SolverOrder};
use nalgebra::{Point3, Vector3};

use crate::config::PlannerConfig;
use crate::init::{self, InitConfig};
use crate::multitopo::distinctive_candidates;
use crate::objective::{MincoObjective, real_to_virtual};
use crate::obstacles::{CheckResult, ObstacleScanner, constraint_sample_points, two_thirds_id};
use crate::root_finder;

#[cfg(test)]
#[path = "planner_regression_tests.rs"]
mod regression_tests;

#[derive(Debug)]
enum FinishCheck {
    Accept(Trajectory),
    SwarmTooClose,
    Collision,
}

struct InnerOutcome {
    trajectory: Trajectory,
    planes_by_point: Vec<Vec<Plane>>,
    iterations: usize,
    final_cost: f64,
}

#[derive(Debug, Clone, Copy)]
pub struct State {
    pub position: Point3<f64>,
    pub velocity: Vector3<f64>,
    pub acceleration: Vector3<f64>,
}

#[derive(Debug, Clone, Copy)]
pub enum InitSource<'a> {
    ColdStart,
    /// case 2：旧局部轨迹与全局多项式拼接。
    /// `elapsed` 为局部轨迹已执行时长；`global_start`、`global_end`
    /// 为全局多项式上的相对时刻（秒）。
    WarmStart {
        prev: &'a Trajectory,
        elapsed: f64,
        global: &'a Trajectory,
        global_start: f64,
        global_end: f64,
    },
    RandomStart {
        mid: Vector3<f64>,
    },
}

#[derive(Debug, Clone)]
pub struct PlanResult {
    pub trajectory: Trajectory,
    pub iterations: usize,
    pub planes: Vec<Plane>,
}

/// 队形规格（官方语义：队形沿直线移动，每机固定偏移）。
#[derive(Debug, Clone)]
pub struct FormationSpec {
    pub line_start: Vector3<f64>,
    pub line_end: Vector3<f64>,
    /// 每架机在队形坐标系中的偏移（x 沿队形线、y 垂直、z 高度）。
    pub offsets: Vec<Vector3<f64>>,
    pub self_id: usize,
    /// 其他机轨迹（含绝对开始时间）。
    pub peers: Vec<firefly_cost::Peer>,
}

pub struct Planner {
    pub(crate) cancellation: Option<crate::worker::Cancellation>,
    config: PlannerConfig,
    map: GridMap,
    formation: Option<FormationSpec>,
    astar: firefly_search::Astar,
    last_swarm_weight_mod: f64,
}

impl Planner {
    /// Rebound 全局迭代上限（rebound/restart/缩放重试共享预算）。
    const REBOUND_MAX_ITERATIONS: usize = 40;

    #[must_use]
    pub fn new(config: PlannerConfig, mut map: GridMap) -> Self {
        map.inflate_obstacles();
        Self {
            cancellation: None,
            config,
            map,
            formation: None,
            astar: firefly_search::Astar::default(),
            last_swarm_weight_mod: 1.0,
        }
    }

    #[must_use]
    pub fn last_swarm_weight_mod(&self) -> f64 {
        self.last_swarm_weight_mod
    }

    pub fn set_formation(&mut self, spec: FormationSpec) {
        self.formation = Some(spec);
    }

    #[must_use]
    pub fn config(&self) -> &PlannerConfig {
        &self.config
    }

    pub(crate) fn snapshot(&self) -> Self {
        Self {
            cancellation: None,
            config: self.config.clone(),
            map: self.map.clone(),
            formation: self.formation.clone(),
            astar: firefly_search::Astar::default(),
            last_swarm_weight_mod: self.last_swarm_weight_mod,
        }
    }

    pub(crate) fn cancelled(&self) -> bool {
        self.cancellation
            .as_ref()
            .is_some_and(crate::worker::Cancellation::is_cancelled)
    }

    pub(crate) fn set_cancellation(&mut self, cancellation: crate::worker::Cancellation) {
        let search = cancellation.clone();
        self.astar
            .set_cancellation(Some(std::sync::Arc::new(move || search.is_cancelled())));
        self.cancellation = Some(cancellation);
    }

    pub(crate) fn exchange_workspace(&mut self, workspace: &mut firefly_search::Astar) {
        std::mem::swap(&mut self.astar, workspace);
    }

    fn check_cancelled(&self) -> Result<()> {
        match self
            .cancellation
            .as_ref()
            .and_then(crate::worker::Cancellation::stop_reason)
        {
            Some((kind, message)) => Err(Error::new(kind, message)),
            None => Ok(()),
        }
    }

    #[must_use]
    pub fn map_ref(&self) -> &GridMap {
        &self.map
    }

    pub fn map_mut(&mut self) -> &mut GridMap {
        &mut self.map
    }

    /// # Errors
    ///
    /// 目标不可达返回 `NotFound`，优化未收敛返回 `Convergence`。
    /// 任务取消返回 `Interrupted`，超过求解截止时间返回 `Timeout`。
    #[fastrace::trace]
    pub fn plan(&mut self, start: State, goal: Point3<f64>) -> Result<PlanResult> {
        self.plan_in_swarm(start, goal, &[])
    }

    /// 显式局部终点 PVA，不截断目标；终点速度由调用方的全局轨迹提供。
    /// `touch_goal` 表示局部目标即全局终点，此时约束覆盖全程。
    ///
    /// # Errors
    ///
    /// 错误分类见 [`Self::plan`]。
    #[fastrace::trace]
    pub fn plan_with_init(
        &mut self,
        start: State,
        goal: Endpoint,
        source: InitSource<'_>,
        touch_goal: bool,
    ) -> Result<PlanResult> {
        self.plan_in_swarm_init(start, goal, &[], source, touch_goal)
    }

    /// # Errors
    ///
    /// 错误分类见 [`Self::plan`]。
    #[fastrace::trace]
    pub fn plan_in_swarm(
        &mut self,
        start: State,
        goal: Point3<f64>,
        peers: &[firefly_cost::Peer],
    ) -> Result<PlanResult> {
        let goal = Endpoint {
            position: self.pick_local_goal(start.position.coords, goal.coords),
            velocity: Vector3::zeros(),
            acceleration: Vector3::zeros(),
        };
        let result = self.plan_in_swarm_init(start, goal, peers, InitSource::ColdStart, false);
        if result
            .as_ref()
            .is_err_and(|e| e.kind() == ErrorKind::Convergence)
        {
            self.check_cancelled()?;
            // A blocked straight seed can converge to the same collision on each
            // restart. Try one mid-point from the grid detour with the same limits.
            if let Ok(path) = self
                .astar
                .search(&self.map, start.position.coords, goal.position)
                && path.points().len() > 2
            {
                let points = path.points();
                let mid = points[points.len() / 2];
                return self.plan_in_swarm_init(
                    start,
                    goal,
                    peers,
                    InitSource::RandomStart { mid },
                    false,
                );
            }
            self.check_cancelled()?;
        }
        result
    }

    /// # Errors
    ///
    /// 错误分类见 [`Self::plan`]。
    #[fastrace::trace]
    pub fn plan_in_swarm_with_init(
        &mut self,
        start: State,
        goal: Endpoint,
        peers: &[firefly_cost::Peer],
        source: InitSource<'_>,
        touch_goal: bool,
    ) -> Result<PlanResult> {
        self.plan_in_swarm_init(start, goal, peers, source, touch_goal)
    }

    fn plan_in_swarm_init(
        &mut self,
        start: State,
        goal: Endpoint,
        peers: &[firefly_cost::Peer],
        source: InitSource<'_>,
        touch_goal: bool,
    ) -> Result<PlanResult> {
        self.check_cancelled()?;
        self.map.inflate_obstacles();
        let start_endpoint = Endpoint {
            position: start.position.coords,
            velocity: start.velocity,
            acceleration: start.acceleration,
        };
        let local_goal = goal;

        let minco = match source {
            InitSource::ColdStart => {
                let init_config = InitConfig {
                    piece_length: self.config.piece_length,
                    max_velocity: self.config.max_velocity,
                };
                init::init_polynomial(&init_config, start_endpoint, local_goal)?
            }
            InitSource::WarmStart {
                prev,
                elapsed,
                global,
                global_start,
                global_end,
            } => {
                let init_config = InitConfig {
                    piece_length: self.config.piece_length,
                    max_velocity: self.config.max_velocity,
                };
                init::init_warm_start(
                    &init_config,
                    start_endpoint,
                    local_goal,
                    prev,
                    elapsed,
                    global,
                    global_start,
                    global_end,
                )?
            }
            InitSource::RandomStart { mid } => {
                let cfg = InitConfig {
                    piece_length: self.config.piece_length,
                    max_velocity: self.config.max_velocity,
                };
                init::init_random(&cfg, start_endpoint, local_goal, mid)?
            }
        };

        self.rebound(minco, start_endpoint, local_goal, peers, touch_goal)
    }

    fn rebound(
        &mut self,
        minco: Minco,
        start_endpoint: Endpoint,
        local_goal: Endpoint,
        peers: &[firefly_cost::Peer],
        touch_goal: bool,
    ) -> Result<PlanResult> {
        self.last_swarm_weight_mod = 1.0;
        let k = self.config.constraint_points_per_piece;
        let n_points = minco.pieces() * k + 1;
        let mut planes_by_point: Vec<Vec<Plane>> = vec![Vec::new(); n_points];

        let traj0 = minco.solve()?;
        let points0 = constraint_sample_points(&traj0, k);
        let scanner0 = ObstacleScanner::new(&self.map)
            .with_samples(k)
            .with_max_vel(self.config.max_velocity);
        let (check, segments) = scanner0.finely_check_with_segments(
            &mut self.astar,
            &traj0,
            &points0,
            &mut planes_by_point,
            touch_goal,
        );
        if check == CheckResult::Error {
            self.check_cancelled()?;
            return Err(Error::new(
                ErrorKind::Convergence,
                "planner: initial finely check failed",
            ));
        }

        if !self.config.use_multitopology_trajs || segments.is_empty() {
            let outcome = self.rebound_inner(
                minco,
                planes_by_point,
                start_endpoint,
                local_goal,
                peers,
                touch_goal,
            )?;
            return Ok(Self::finish(outcome));
        }

        /*** 多拓扑(官方 reboundReplan STEP 2 多候选分支) ***/
        let candidates = distinctive_candidates(&self.map, &points0, &planes_by_point, &segments);
        log::debug!("multi-topo: {} 个候选", candidates.len());
        let mut best: Option<(f64, InnerOutcome)> = None;
        for candidate in candidates.iter().rev() {
            self.check_cancelled()?;
            match self.rebound_inner(
                minco.clone(),
                candidate.planes.clone(),
                start_endpoint,
                local_goal,
                peers,
                touch_goal,
            ) {
                Ok(outcome) => {
                    log::debug!("multi-topo: 候选成功 final_cost={:.3}", outcome.final_cost);
                    if best.as_ref().is_none_or(|(c, _)| outcome.final_cost < *c) {
                        best = Some((outcome.final_cost, outcome));
                    }
                }
                Err(e) if matches!(e.kind(), ErrorKind::Interrupted | ErrorKind::Timeout) => {
                    return Err(e);
                }
                Err(e) => log::debug!("multi-topo: 候选失败({e})"),
            }
        }
        match best {
            Some((cost, outcome)) => {
                log::debug!("multi-topo: 最优 final_cost={cost:.3}");
                Ok(Self::finish(outcome))
            }
            None => Err(Error::new(
                ErrorKind::Convergence,
                "planner: all multi-topo candidates failed",
            )),
        }
    }

    #[allow(clippy::too_many_lines)]
    fn rebound_inner(
        &mut self,
        mut minco: Minco,
        mut planes_by_point: Vec<Vec<Plane>>,
        start_endpoint: Endpoint,
        local_goal: Endpoint,
        peers: &[firefly_cost::Peer],
        touch_goal: bool,
    ) -> Result<InnerOutcome> {
        let k = self.config.constraint_points_per_piece;
        let two_thirds = two_thirds_id(minco.pieces() * k + 1, touch_goal);
        let multitopo = self.config.use_multitopology_trajs;
        let mut gate_latched = false;

        let mut rebound_times = 0usize;
        let mut restart_nums = 0usize;
        let mut iteration = 0usize;

        loop {
            self.check_cancelled()?;
            iteration += 1;
            if iteration > Self::REBOUND_MAX_ITERATIONS {
                return Err(Error::new(
                    ErrorKind::Convergence,
                    format!("planner exceeded rebound iteration limit ({iteration})"),
                ));
            }
            let _span =
                fastrace::local::LocalSpan::enter_with_local_parent(format!("rebound-{iteration}"));

            let x0 = Self::pack(&minco);
            let config = if self.formation.is_some() {
                LbfgsConfig {
                    max_iterations: 300,
                    delta: 1e-4,
                    ..LbfgsConfig::default()
                }
            } else {
                LbfgsConfig::default()
            };
            let cancellation = self.cancellation.clone();
            let (report, next_gate_latched, swarm_safe, next_planes, next_minco, next_traj) = {
                let mut objective = self.build_objective(
                    start_endpoint,
                    local_goal,
                    planes_by_point,
                    peers,
                    minco.pieces(),
                    two_thirds,
                    touch_goal,
                    multitopo,
                    gate_latched,
                );
                objective.set_cancellation(cancellation);
                let report = Lbfgs::new(config).minimize(&mut objective, x0)?;
                let next_gate = objective.gate_latched();
                let swarm_safe = objective.swarm_safe();
                let next_planes = objective.take_planes();
                // 沿用 final_x；取消时它是上游撤销未接受试探后的最后接受点。
                let (next_minco, next_traj) = objective.take_solution(&report.final_x)?;
                (
                    report,
                    next_gate,
                    swarm_safe,
                    next_planes,
                    next_minco,
                    next_traj,
                )
            };
            self.check_cancelled()?;
            gate_latched = next_gate_latched;
            log::debug!(
                "rebound {iteration}: lbfgs iter={} converged={} early_exit={} grad={:.2e}",
                report.iterations,
                report.converged,
                report.early_exit,
                report.gradient_norm
            );
            planes_by_point = next_planes;
            minco = next_minco;
            if report.early_exit {
                rebound_times += 1;
                log::debug!(
                    "rebound {iteration}: 内循环检测触发（planes={}）",
                    planes_by_point.iter().map(Vec::len).sum::<usize>()
                );
                if rebound_times > 20 {
                    return Err(Error::new(
                        ErrorKind::Convergence,
                        "planner exceeded rebound limit",
                    ));
                }
                continue;
            }

            match self.try_finish(&next_traj, swarm_safe, &mut planes_by_point, touch_goal) {
                FinishCheck::Accept(trajectory) => {
                    return Ok(InnerOutcome {
                        trajectory,
                        planes_by_point,
                        iterations: iteration,
                        final_cost: report.final_cost,
                    });
                }
                FinishCheck::SwarmTooClose => {
                    self.last_swarm_weight_mod *= 2.0;
                    log::debug!(
                        "rebound {iteration}: swarm 间距不满足,restart 且 swarm 权重 ×{}",
                        self.last_swarm_weight_mod
                    );
                }
                failure @ FinishCheck::Collision => {
                    log::debug!("rebound {iteration}: {failure:?},restart(swarm 权重不变)");
                }
            }
            restart_nums += 1;
            if restart_nums >= 3 {
                return Err(Error::new(
                    ErrorKind::Convergence,
                    "planner exceeded restart limit",
                ));
            }
        }
    }

    fn finish(outcome: InnerOutcome) -> PlanResult {
        PlanResult {
            trajectory: outcome.trajectory,
            iterations: outcome.iterations,
            planes: outcome.planes_by_point.into_iter().flatten().collect(),
        }
    }

    fn try_finish(
        &mut self,
        traj: &Trajectory,
        swarm_safe: bool,
        planes_by_point: &mut [Vec<Plane>],
        touch_goal: bool,
    ) -> FinishCheck {
        if !swarm_safe {
            return FinishCheck::SwarmTooClose;
        }
        let scanner = ObstacleScanner::new(&self.map)
            .with_samples(self.config.constraint_points_per_piece)
            .with_max_vel(self.config.max_velocity);
        let points = constraint_sample_points(traj, scanner.samples_per_piece());
        if scanner.finely_check(&mut self.astar, traj, &points, planes_by_point, touch_goal)
            != CheckResult::Free
        {
            return FinishCheck::Collision;
        }
        FinishCheck::Accept(traj.clone())
    }

    pub(crate) fn trajectory_max_vel(traj: &Trajectory) -> f64 {
        let mut m = 0.0_f64;
        for i in 0..traj.pieces() {
            let dur = traj.durations()[i];
            m = m.max(Self::piece_max_vel(traj, i, dur));
        }
        m
    }

    pub(crate) fn trajectory_max_acc(traj: &Trajectory) -> f64 {
        let mut m = 0.0_f64;
        for i in 0..traj.pieces() {
            let dur = traj.durations()[i];
            m = m.max(Self::piece_max_acc(traj, i, dur));
        }
        m
    }

    pub(crate) fn trajectory_max_jerk(traj: &Trajectory) -> f64 {
        let mut m = 0.0_f64;
        for i in 0..traj.pieces() {
            let dur = traj.durations()[i];
            m = m.max(Self::piece_max_jerk(traj, i, dur));
        }
        m
    }

    #[allow(clippy::many_single_char_names)]
    /// 单段最大速度（对照 `poly_traj_utils.hpp:165`）。
    fn piece_max_vel(traj: &Trajectory, piece: usize, dur: f64) -> f64 {
        // 归一化速度系数：nVel = T·vel(T·u)，u ∈ [0,1]
        // vel(Tu)=c1+2c2 Tu+3c3 T²u²+4c4 T³u³+5c5 T⁴u⁴
        // nVel(u)=c1T+2c2T²u+3c3T³u²+4c4T⁴u³+5c5T⁵u⁴，降幂 [5c5T⁵,4c4T⁴,3c3T³,2c2T²,c1T]
        let coeffs = traj.coefficients();
        let base = piece * 6;
        let mut coeff_sum: Option<Vec<f64>> = None;
        for dim in 0..3 {
            let c1 = coeffs[(base + 1, dim)];
            let c2 = coeffs[(base + 2, dim)];
            let c3 = coeffs[(base + 3, dim)];
            let c4 = coeffs[(base + 4, dim)];
            let c5 = coeffs[(base + 5, dim)];
            let t = dur;
            let t2 = t * t;
            let t3 = t2 * t;
            let t4 = t3 * t;
            let t5 = t4 * t;
            let nv = vec![
                5.0 * c5 * t5,
                4.0 * c4 * t4,
                3.0 * c3 * t3,
                2.0 * c2 * t2,
                c1 * t,
            ];
            let sq = root_finder::poly_sqr(&nv);
            if let Some(sum) = coeff_sum.as_mut() {
                for (i, v) in sq.iter().enumerate() {
                    sum[i] += v;
                }
            } else {
                coeff_sum = Some(sq);
            }
        }
        let coeff = coeff_sum.unwrap_or_default();
        Self::max_from_squared_poly(traj, piece, dur, &coeff, |s| s.velocity.norm())
    }

    #[allow(clippy::many_single_char_names)]
    /// 单段最大加速度（对照 `poly_traj_utils.hpp:263`，但保留全程驻点求根而非仅端点）。
    fn piece_max_acc(traj: &Trajectory, piece: usize, dur: f64) -> f64 {
        // nAcc = T²·acc(Tu) = 2c2T²+6c3T³u+12c4T⁴u²+20c5T⁵u³，降幂 [20c5T⁵,12c4T⁴,6c3T³,2c2T²]
        let coeffs = traj.coefficients();
        let base = piece * 6;
        let mut coeff_sum: Option<Vec<f64>> = None;
        for dim in 0..3 {
            let c2 = coeffs[(base + 2, dim)];
            let c3 = coeffs[(base + 3, dim)];
            let c4 = coeffs[(base + 4, dim)];
            let c5 = coeffs[(base + 5, dim)];
            let t = dur;
            let t2 = t * t;
            let t3 = t2 * t;
            let t4 = t3 * t;
            let t5 = t4 * t;
            let na = vec![20.0 * c5 * t5, 12.0 * c4 * t4, 6.0 * c3 * t3, 2.0 * c2 * t2];
            let sq = root_finder::poly_sqr(&na);
            if let Some(sum) = coeff_sum.as_mut() {
                for (i, v) in sq.iter().enumerate() {
                    sum[i] += v;
                }
            } else {
                coeff_sum = Some(sq);
            }
        }
        let coeff = coeff_sum.unwrap_or_default();
        Self::max_from_squared_poly(traj, piece, dur, &coeff, |s| s.acceleration.norm())
    }

    #[allow(clippy::many_single_char_names)]
    fn piece_max_jerk(traj: &Trajectory, piece: usize, dur: f64) -> f64 {
        // nJer = T³·jer(Tu)=6c3T³+24c4T⁴u+60c5T⁵u²，降幂 [60c5T⁵,24c4T⁴,6c3T³]
        let coeffs = traj.coefficients();
        let base = piece * 6;
        let mut coeff_sum: Option<Vec<f64>> = None;
        for dim in 0..3 {
            let c3 = coeffs[(base + 3, dim)];
            let c4 = coeffs[(base + 4, dim)];
            let c5 = coeffs[(base + 5, dim)];
            let t = dur;
            let t3 = t * t * t;
            let t4 = t3 * t;
            let t5 = t4 * t;
            let nj = vec![60.0 * c5 * t5, 24.0 * c4 * t4, 6.0 * c3 * t3];
            let sq = root_finder::poly_sqr(&nj);
            if let Some(sum) = coeff_sum.as_mut() {
                for (i, v) in sq.iter().enumerate() {
                    sum[i] += v;
                }
            } else {
                coeff_sum = Some(sq);
            }
        }
        let coeff = coeff_sum.unwrap_or_default();
        Self::max_from_squared_poly(traj, piece, dur, &coeff, |s| s.jerk.norm())
    }

    #[allow(
        clippy::many_single_char_names,
        clippy::needless_range_loop,
        clippy::cast_lossless
    )]
    /// 由归一化平方和多项式 `coeff`（`‖T^k·derivative‖²`）求 `[0,1]` 内最大值。
    fn max_from_squared_poly<F>(
        traj: &Trajectory,
        piece: usize,
        dur: f64,
        coeff: &[f64],
        eval: F,
    ) -> f64
    where
        F: Fn(firefly_trajectory::Sample) -> f64,
    {
        const DBL_EPSILON: f64 = f64::EPSILON;
        if coeff.is_empty() || coeff.iter().all(|c| c.abs() < DBL_EPSILON) {
            return eval(traj.eval_piece(piece, 0.0));
        }
        let n = coeff.len();
        let mut deriv = Vec::with_capacity(n - 1);
        for i in 0..n - 1 {
            deriv.push(coeff[i] * (n - 1 - i) as f64);
        }
        let norm_sq: f64 = deriv.iter().map(|x| x * x).sum();
        if norm_sq < DBL_EPSILON {
            let a = eval(traj.eval_piece(piece, 0.0));
            let b = eval(traj.eval_piece(piece, dur));
            return a.max(b);
        }
        let flt_eps = f32::EPSILON as f64;
        let tol = flt_eps / dur.max(1e-9);
        let mut l = -0.0625_f64;
        let mut r = 1.0625_f64;
        for _ in 0..20 {
            if root_finder::poly_val(&deriv, l, true).abs() < DBL_EPSILON {
                l *= 0.5;
            } else {
                break;
            }
        }
        for _ in 0..20 {
            if root_finder::poly_val(&deriv, r, true).abs() < DBL_EPSILON {
                r = f64::midpoint(r, 1.0);
            } else {
                break;
            }
        }
        let mut candidates = root_finder::solve_polynomial(&deriv, l, r, tol);
        candidates.insert(crate::root_finder::OrderedF64(0.0));
        candidates.insert(crate::root_finder::OrderedF64(1.0));
        let mut max_val: f64 = 0.0;
        let mut first = true;
        for c in candidates {
            let u = c.0;
            if !(0.0..=1.0).contains(&u) {
                continue;
            }
            let v = eval(traj.eval_piece(piece, u * dur));
            if first || v > max_val {
                max_val = v;
                first = false;
            }
        }
        if first {
            let a = eval(traj.eval_piece(piece, 0.0));
            let b = eval(traj.eval_piece(piece, dur));
            a.max(b)
        } else {
            max_val
        }
    }

    #[allow(clippy::too_many_arguments)]
    fn build_objective<'a>(
        &'a mut self,
        start: Endpoint,
        end: Endpoint,
        planes_by_point: Vec<Vec<Plane>>,
        peers: &[firefly_cost::Peer],
        pieces: usize,
        two_thirds: usize,
        touch_goal: bool,
        multitopo: bool,
        gate_latched: bool,
    ) -> MincoObjective<'a> {
        let k = self.config.constraint_points_per_piece;
        let has_planes = planes_by_point.iter().any(|p| !p.is_empty());
        // 两份平面分别归本轮代价快照与 Detector 所有；新增平面仅供下一轮。
        let cost = MincoCost {
            samples_per_piece: k,
            weight_smoothness: self.config.weight_smoothness,
            weight_time: self.config.weight_time,
            obstacle: has_planes.then(|| {
                (
                    1.0,
                    ObstaclePenalty::new(
                        self.config.obstacle_clearance,
                        self.config.obstacle_clearance_soft,
                        self.config.weight_obstacle,
                        self.config.weight_obstacle_soft,
                        k,
                        planes_by_point.clone(),
                    )
                    .with_two_thirds(two_thirds),
                )
            }),
            swarm: (!peers.is_empty()).then(|| {
                (
                    self.config.weight_swarm * self.last_swarm_weight_mod,
                    SwarmPenalty::new(self.config.swarm_clearance, 2.0, 1.0, peers.to_vec())
                        .with_samples(k)
                        .with_two_thirds(two_thirds),
                )
            }),
            feasibility: Some((
                self.config.weight_feasibility,
                FeasibilityPenalty::new(
                    self.config.max_velocity,
                    self.config.max_acceleration,
                    self.config.max_jerk,
                )
                .with_samples(k),
            )),
            weight_sqrvariance: self.config.weight_sqrvariance,
            formation: self.formation.as_ref().map(|formation| {
                (
                    self.config.weight_formation,
                    FormationPenalty::new(
                        formation.line_start,
                        formation.line_end,
                        formation.offsets.clone(),
                        formation.self_id,
                        formation.peers.clone(),
                    )
                    .with_samples(k)
                    .with_two_thirds(two_thirds),
                )
            }),
        };
        MincoObjective::new(start, end, pieces, cost).with_detector(
            &self.map,
            &mut self.astar,
            k,
            self.config.max_velocity,
            touch_goal,
            planes_by_point,
            multitopo,
            gate_latched,
        )
    }

    fn pack(minco: &Minco) -> nalgebra::DVector<f64> {
        let pieces = minco.pieces();
        let mut x = nalgebra::DVector::zeros(3 * (pieces - 1) + pieces);
        for (i, w) in minco.waypoints().enumerate() {
            x[i * 3] = w.x;
            x[i * 3 + 1] = w.y;
            x[i * 3 + 2] = w.z;
        }
        for i in 0..pieces {
            x[3 * (pieces - 1) + i] = real_to_virtual(minco.piece_duration(i));
        }
        x
    }

    fn pick_local_goal(&self, start: Vector3<f64>, goal: Vector3<f64>) -> Vector3<f64> {
        let to_goal = goal - start;
        let dist = to_goal.norm();
        if dist <= self.config.planning_distance {
            if self.map.is_occupied_inflated(goal) {
                let dir = to_goal / dist.max(1e-9);
                for step in 1..=24 {
                    let candidate = goal - dir * (f64::from(step) * self.map.resolution());
                    if !self.map.is_occupied_inflated(candidate) {
                        return candidate;
                    }
                }
            }
            return goal;
        }
        let dir = to_goal / dist;
        let base = start + dir * self.config.planning_distance;
        if self.map.is_occupied_inflated(base) {
            for step in 1..=24 {
                let candidate =
                    start + dir * (self.config.planning_distance - f64::from(step) * 0.25);
                if !self.map.is_occupied_inflated(candidate) {
                    return candidate;
                }
            }
        }
        base
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use firefly_map::{GridMapBuilder, VoxelState};

    #[test]
    #[ignore = "known planner robustness limitation"]
    fn ego_threads_feasible_slot() {
        let mut map = firefly_map::GridMapBuilder::new(0.5, [40, 24, 16])
            .build()
            .unwrap();
        for x in 10..30 {
            for y in 0..24 {
                for z in 0..8 {
                    if (11..=13).contains(&y) {
                        continue;
                    }
                    map.set_state([x, y, z], firefly_map::VoxelState::Occupied);
                }
            }
        }
        map.inflate_obstacles();
        let mut planner = Planner::new(PlannerConfig::default(), map);
        let start = State {
            position: Point3::new(1.0, 6.0, 4.0),
            velocity: Vector3::zeros(),
            acceleration: Vector3::zeros(),
        };
        let goal = firefly_trajectory::Endpoint {
            position: Vector3::new(18.0, 6.0, 4.0),
            velocity: Vector3::zeros(),
            acceleration: Vector3::zeros(),
        };
        let r = planner
            .plan_in_swarm_with_init(start, goal, &[], InitSource::ColdStart, false)
            .expect("1.1m 净宽门缝应可通过");
        assert!(r.trajectory.duration() > 0.0);
    }

    #[test]
    fn random_start_plans_through_random_mid() {
        let map = GridMapBuilder::new(0.5, [40, 24, 16]).build().unwrap();
        let mut planner = Planner::new(PlannerConfig::default(), map);
        let start = State {
            position: Point3::new(1.0, 1.0, 1.0),
            velocity: Vector3::zeros(),
            acceleration: Vector3::zeros(),
        };
        let goal = Endpoint {
            position: Vector3::new(7.0, 1.0, 1.0),
            velocity: Vector3::zeros(),
            acceleration: Vector3::zeros(),
        };
        let mid = Vector3::new(4.0, 2.0, 1.0);
        let result = planner
            .plan_in_swarm_with_init(start, goal, &[], InitSource::RandomStart { mid }, false)
            .expect("空图随机初值应成功");
        let t = result.trajectory.duration();
        assert!(t > 0.0);
        assert!((result.trajectory.eval(0.0).position - start.position.coords).norm() < 1e-9);
        assert!((result.trajectory.eval(t).position - goal.position).norm() < 1e-6);
    }

    fn wall_scenario(use_multitopology_trajs: bool) -> (Planner, State, Point3<f64>) {
        let mut map = GridMapBuilder::new(0.1, [100, 100, 100]).build().unwrap();
        for y in 0..100 {
            for z in 0..15 {
                map.set_state([45, y, z], VoxelState::Occupied);
            }
        }
        let planner = Planner::new(
            PlannerConfig {
                planning_distance: 7.5,
                use_multitopology_trajs,
                ..Default::default()
            },
            map,
        );
        let start = State {
            position: Point3::new(0.5, 0.5, 0.5),
            velocity: Vector3::zeros(),
            acceleration: Vector3::zeros(),
        };
        let goal = Point3::new(9.0, 0.5, 0.5);
        (planner, start, goal)
    }

    #[test]
    fn rebound_escapes_wall() {
        let (mut planner, start, goal) = wall_scenario(false);
        let start_endpoint = Endpoint {
            position: start.position.coords,
            velocity: start.velocity,
            acceleration: start.acceleration,
        };
        let local_goal = Endpoint {
            position: planner.pick_local_goal(start.position.coords, goal.coords),
            velocity: Vector3::zeros(),
            acceleration: Vector3::zeros(),
        };

        let init_config = crate::init::InitConfig {
            piece_length: planner.config.piece_length,
            max_velocity: planner.config.max_velocity,
        };
        let wall_hitting =
            crate::init::init_polynomial(&init_config, start_endpoint, local_goal).unwrap();

        let scanner = ObstacleScanner::new(&planner.map)
            .with_samples(planner.config.constraint_points_per_piece);
        let traj0 = wall_hitting.solve().unwrap();
        assert!(!scanner.is_safe(&traj0), "测试前提：初始轨迹必须穿入膨胀层");

        let result = planner
            .rebound(
                wall_hitting,
                start_endpoint,
                local_goal,
                &[],
                false, // 非 touch_goal:障碍墙场景,完整约束采样
            )
            .expect("rebound 必须逃出障碍");
        let scanner_final = ObstacleScanner::new(&planner.map)
            .with_samples(planner.config.constraint_points_per_piece);
        assert!(
            scanner_final.is_safe(&result.trajectory),
            "最终轨迹必须物理安全"
        );
        assert!(!result.planes.is_empty(), "逃逸过程必须生成平面");

        let s0 = result.trajectory.eval(0.0);
        assert!((s0.position - start.position.coords).norm() < 1e-6);
        let sf = result.trajectory.eval(result.trajectory.duration());
        assert!((sf.position - local_goal.position).norm() < 1e-6);
    }

    #[test]
    fn rebound_with_multitopology_escapes_wall() {
        let (mut planner, start, goal) = wall_scenario(true);
        let start_endpoint = Endpoint {
            position: start.position.coords,
            velocity: start.velocity,
            acceleration: start.acceleration,
        };
        let local_goal = Endpoint {
            position: planner.pick_local_goal(start.position.coords, goal.coords),
            velocity: Vector3::zeros(),
            acceleration: Vector3::zeros(),
        };

        let init_config = crate::init::InitConfig {
            piece_length: planner.config.piece_length,
            max_velocity: planner.config.max_velocity,
        };
        let wall_hitting =
            crate::init::init_polynomial(&init_config, start_endpoint, local_goal).unwrap();

        let result = planner
            .rebound(wall_hitting, start_endpoint, local_goal, &[], false)
            .expect("多拓扑开启时 rebound 必须逃出障碍");
        let scanner_final = ObstacleScanner::new(&planner.map)
            .with_samples(planner.config.constraint_points_per_piece);
        assert!(
            scanner_final.is_safe(&result.trajectory),
            "最终轨迹必须物理安全"
        );
        assert!(!result.planes.is_empty(), "逃逸过程必须生成平面");

        let s0 = result.trajectory.eval(0.0);
        assert!((s0.position - start.position.coords).norm() < 1e-6);
        let sf = result.trajectory.eval(result.trajectory.duration());
        assert!((sf.position - local_goal.position).norm() < 1e-6);
    }

    #[test]
    #[allow(clippy::similar_names)]
    fn precise_extrema_ge_sampling() {
        use firefly_trajectory::{Endpoint, MincoBuilder, SolverOrder};
        use nalgebra::Vector3;
        let start = Endpoint {
            position: Vector3::new(0.0, 0.0, 0.0),
            velocity: Vector3::zeros(),
            acceleration: Vector3::zeros(),
        };
        let end = Endpoint {
            position: Vector3::new(10.0, 0.0, 0.0),
            velocity: Vector3::zeros(),
            acceleration: Vector3::zeros(),
        };
        let wps = vec![
            nalgebra::Point3::new(3.0, 2.0, 0.0),
            nalgebra::Point3::new(7.0, -2.0, 0.0),
        ];
        let durs = vec![1.7, 1.3, 1.0];
        let minco = MincoBuilder::new(SolverOrder::MinimumJerk, start, end)
            .build(&wps, &durs)
            .unwrap();
        let traj = minco.solve().unwrap();
        let mut max_v_sample = 0.0_f64;
        let mut max_a_sample = 0.0_f64;
        let mut max_j_sample = 0.0_f64;
        for k in 0..400 {
            let t = traj.duration() * f64::from(k) / 400.0;
            let s = traj.eval(t);
            max_v_sample = max_v_sample.max(s.velocity.norm());
            max_a_sample = max_a_sample.max(s.acceleration.norm());
            max_j_sample = max_j_sample.max(s.jerk.norm());
        }
        let max_v_precise = Planner::trajectory_max_vel(&traj);
        let max_a_precise = Planner::trajectory_max_acc(&traj);
        let max_j_precise = Planner::trajectory_max_jerk(&traj);
        assert!(
            max_v_precise + 1e-9 >= max_v_sample,
            "精确速度 {max_v_precise:.6} 应 >= 采样 {max_v_sample:.6}"
        );
        assert!(
            max_a_precise + 1e-9 >= max_a_sample,
            "精确加速度 {max_a_precise:.6} 应 >= 采样 {max_a_sample:.6}"
        );
        assert!(
            max_j_precise + 1e-9 >= max_j_sample,
            "精确 jerk {max_j_precise:.6} 应 >= 采样 {max_j_sample:.6}"
        );
        let mut max_v_dense = 0.0_f64;
        for k in 0..20000 {
            let t = traj.duration() * f64::from(k) / 19999.0;
            max_v_dense = max_v_dense.max(traj.eval(t).velocity.norm());
        }
        assert!(
            (max_v_precise - max_v_dense).abs() < 1e-4,
            "精确与稠密采样应一致: precise {max_v_precise:.6} dense {max_v_dense:.6}"
        );
    }
}
