use firefly_error::Result;
use firefly_map::GridMap;
use firefly_trajectory::{Endpoint, MincoBuilder, SolverOrder, Trajectory};
use nalgebra::{Point3, Vector3};
use rand::RngExt;

use crate::obstacles::{ObstacleScanner, PointsToCheck};
use crate::planner::{InitSource, PlanResult, Planner, State};

/// 重规划触发阈值（秒，官方 `fsm/thresh_replan_time`）。
pub const DEFAULT_REPLAN_THRESH: f64 = 1.0;
/// 急停时限（秒，官方 `fsm/emergency_time`）：同步 FSM 先尝试重规划；异步
/// 安全回调在剩余碰撞时间小于该值时直接急停，并以此限制求解任务的年龄。
pub const DEFAULT_EMERGENCY_TIME: f64 = 1.0;
/// 急停恢复速度阈值（m/s）：fail-safe 允许且测量速度低于该值才从急停
/// 恢复重规划（官方 `EMERGENCY_STOP` case 的 0.1）。
pub const DEFAULT_EMERGENCY_RECOVER_SPEED: f64 = 0.1;
/// 停车轨迹单段时长（秒，官方 `EmergencyStop` 的两段各 1.0）。
const STOP_PIECE_DURATION: f64 = 1.0;
/// 规划视界（米，官方 `manager/planning_horizon`）。
pub const DEFAULT_PLANNING_HORIZON: f64 = 6.0;
/// 地面高度测量前视距离（米，官方 `measureGroundHeight` 的 `2.0/max_vel` 前方采样）。
const GROUND_LOOKAHEAD_DIST: f64 = 2.0;

#[derive(Debug, Clone, Copy, serde::Deserialize)]
#[serde(default, deny_unknown_fields)]
pub struct ManagerOptions {
    /// 重规划触发阈值（秒）。
    pub replan_thresh: f64,
    /// 规划视界（米）。
    pub planning_horizon: f64,
    /// 急停时限（秒，见 [`DEFAULT_EMERGENCY_TIME`]）。
    pub emergency_time: f64,
    /// 急停恢复速度阈值（m/s，见 [`DEFAULT_EMERGENCY_RECOVER_SPEED`]）。
    pub emergency_recover_speed: f64,
}

impl Default for ManagerOptions {
    fn default() -> Self {
        Self {
            replan_thresh: DEFAULT_REPLAN_THRESH,
            planning_horizon: DEFAULT_PLANNING_HORIZON,
            emergency_time: DEFAULT_EMERGENCY_TIME,
            emergency_recover_speed: DEFAULT_EMERGENCY_RECOVER_SPEED,
        }
    }
}

#[derive(Debug, Clone)]
pub struct LocalTraj {
    pub traj: Trajectory,
    /// Yaw is stored in x, with the same piece durations as position.
    pub yaw: Trajectory,
    /// 轨迹起始时刻（管理器时钟，秒）；检查点/监控的时间原点。
    pub start_time: f64,
    /// 非空的执行期碰撞检查点；采样退化的轨迹不入执行。
    pub points_to_check: PointsToCheck,
    /// 成功入库时递增；接收方据此丢弃过期轨迹。
    pub traj_id: u32,
}

impl LocalTraj {
    /// Earliest possible contact time on the chords spanning the supplied future checkpoints.
    pub(crate) fn first_blocked_chord<'a>(
        &self,
        map: &GridMap,
        from: f64,
        points: impl Iterator<Item = &'a crate::obstacles::SamplePoint>,
    ) -> Option<f64> {
        let mut t0 = from.max(0.);
        let mut p0 = self.traj.eval(t0).position;
        for &(t, p) in points {
            if !map.segment_is_clear(p0, p, firefly_map::SegmentRule::KnownObstacles) {
                return Some(t0);
            }
            t0 = t;
            p0 = p;
        }
        None
    }
}

#[derive(Debug, Clone)]
pub(crate) struct SwarmTraj {
    pub(crate) traj: Trajectory,
    /// 轨迹起始时刻（管理器时钟，秒）：预测对齐用（官方
    /// `t_X = t + (my_start_time - other_start_time)`）。
    pub(crate) start_time: f64,
    /// 该机期望净距（米，官方 `des_clearance`）：检查阈值 =
    /// `swarm_clearance + des_clearance`。
    pub(crate) des_clearance: f64,
}

pub(crate) struct Horizon {
    /// 局部目标位置（地图系，米）：全局轨迹上距当前位置 `planning_horizon`
    /// 的等时步进点，或全局终点。
    pub(crate) target: Vector3<f64>,
    /// 局部目标处期望速度（地图系，m/s）：距全局终点 < 刹车距离
    /// `max_vel²/(2·max_acc)` 时取零速，否则取全局轨迹在该时刻的速度。
    pub(crate) target_vel: Vector3<f64>,
    /// 局部目标是否即全局终点（官方 `touch_goal`，影响约束采样是否覆盖
    /// 全程/碰撞监控扫描上界）。
    pub(crate) touch_goal: bool,
}
impl Horizon {
    pub(crate) fn endpoint(&self) -> Endpoint {
        Endpoint {
            position: self.target,
            velocity: self.target_vel,
            acceleration: Vector3::zeros(),
        }
    }
}

#[derive(Clone)]
pub(crate) struct GlobalTraj {
    /// MINCO 时间参数化轨迹（官方 `planGlobalTrajWaypoints` 产出）：
    /// `eval(t)` 的 t ∈ [0, `duration`]，t=0 起点、t=duration 终点。
    pub(crate) traj: Trajectory,
    /// 轨迹锚点（管理器时钟，秒，官方 `global_start_time`）：
    /// `eval(t - start_time)` 定位到世界时刻 `t`。
    pub(crate) start_time: f64,
    /// 当前局部目标对应的全局轨迹时间（管理器时钟，秒，官方
    /// `glb_t_of_lc_tgt`）：局部目标选取的步进游标。
    pub(crate) glb_t_of_lc_tgt: f64,
    /// 上一局部目标对应的全局轨迹时间（管理器时钟，秒，官方
    /// `last_glb_t_of_lc_tgt`）：暖启动内点拼接的段起点。
    pub(crate) last_glb_t_of_lc_tgt: f64,
}

impl GlobalTraj {
    fn new(traj: Trajectory, world_time: f64) -> Self {
        Self {
            traj,
            start_time: world_time,
            glb_t_of_lc_tgt: world_time,
            last_glb_t_of_lc_tgt: -1.0,
        }
    }
}

pub struct PlannerManager {
    pub(crate) planner: Planner,
    configured_wall: Option<firefly_map::VirtualWall>,
    pub(crate) options: ManagerOptions,
    pub(crate) global_path: Vec<Vector3<f64>>,
    pub(crate) global: GlobalTraj,
    pub(crate) goal: Point3<f64>,
    requested_goal: Option<Point3<f64>>,
    pub(crate) local: Option<LocalTraj>,
    pub(crate) traj_id: u32,
    pub(crate) last_result: Option<PlanResult>,
    pub(crate) touch_goal: bool,
    pub(crate) replans: usize,
    pub(crate) swarm: Vec<Option<SwarmTraj>>,
    pub(crate) have_recv_pre_agent: bool,
    pub(crate) consecutive_failures: u32,
    pub(crate) motion_context: Option<crate::motion::MotionContext>,
    goal_yaw: Option<f64>,
    passage_velocity: Vector3<f64>,
}

impl PlannerManager {
    pub fn update_motion_context(&mut self, context: crate::motion::MotionContext) {
        self.motion_context = Some(context);
    }

    pub(crate) fn set_goal_motion(
        &mut self,
        yaw: Option<f64>,
        outgoing: Option<Vector3<f64>>,
    ) -> bool {
        let limits = self.planner.config();
        let velocity = outgoing
            .and_then(|leg| {
                let speed = (limits.max_acceleration * leg.norm() / 2.)
                    .sqrt()
                    .min(limits.max_velocity / 2.);
                leg.try_normalize(1e-6).map(|direction| direction * speed)
            })
            .unwrap_or_default();
        if self.goal_yaw == yaw && self.passage_velocity == velocity {
            return false;
        }
        self.goal_yaw = yaw;
        self.passage_velocity = velocity;
        true
    }

    fn initial_yaw(&self, now: f64) -> Vector3<f64> {
        if let Some(local) = &self.local {
            let state = local
                .yaw
                .eval((now - local.start_time).clamp(0., local.yaw.duration()));
            return Vector3::new(state.position.x, state.velocity.x, state.acceleration.x);
        }
        Vector3::new(
            self.motion_context
                .as_ref()
                .map_or(0., |ctx| ctx.measured_yaw),
            0.,
            0.,
        )
    }

    pub(crate) fn snapshot(&self) -> Self {
        Self {
            planner: self.planner.snapshot(),
            configured_wall: self.configured_wall,
            options: self.options,
            global_path: self.global_path.clone(),
            global: self.global.clone(),
            goal: self.goal,
            requested_goal: self.requested_goal,
            local: self.local.clone(),
            traj_id: self.traj_id,
            last_result: None,
            touch_goal: self.touch_goal,
            replans: self.replans,
            swarm: self.swarm.clone(),
            have_recv_pre_agent: self.have_recv_pre_agent,
            consecutive_failures: self.consecutive_failures,
            motion_context: self.motion_context.clone(),
            goal_yaw: self.goal_yaw,
            passage_velocity: self.passage_velocity,
        }
    }
    /// # Errors
    ///
    /// 任务航点不在地图内或全局轨迹构造失败。
    pub fn with_planner(
        planner: Planner,
        options: ManagerOptions,
        start: Vector3<f64>,
        goal: Vector3<f64>,
    ) -> Result<Self> {
        let global_path = global_waypoints(start, goal)?;
        let max_vel = planner.config().max_velocity;
        let global_traj = plan_global_traj_waypoints(
            Endpoint {
                position: start,
                velocity: Vector3::zeros(),
                acceleration: Vector3::zeros(),
            },
            &global_path,
            max_vel,
        )?;
        let global = GlobalTraj::new(global_traj, 0.0);
        let have_recv_pre_agent = planner.config().drone_id <= 0;
        Ok(Self {
            configured_wall: planner.map_ref().virtual_wall(),
            planner,
            options,
            global_path,
            global,
            goal: Point3::from(goal),
            requested_goal: None,
            local: None,
            traj_id: 0,
            last_result: None,
            touch_goal: false,
            replans: 0,
            swarm: Vec::new(),
            have_recv_pre_agent,
            consecutive_failures: 0,
            motion_context: None,
            goal_yaw: None,
            passage_velocity: Vector3::zeros(),
        })
    }
    /// # Errors
    /// 目标非法或全局轨迹生成失败。
    pub fn set_goal(
        &mut self,
        now: f64,
        measured: Option<State>,
        goal: Vector3<f64>,
    ) -> Result<()> {
        if (goal - self.goal.coords).norm() < 1e-6 {
            self.requested_goal = None;
            return Ok(());
        }
        let start = self.global_start(now, measured);
        let global_path = global_waypoints(start.position, goal)?;
        let max_vel = self.planner.config().max_velocity;
        let global_traj = plan_global_traj_waypoints(start, &global_path, max_vel)?;
        log::info!(
            "目标更新为 ({:.1},{:.1},{:.1})：全局引导 {} 点，长度 {:.1}m",
            goal.x,
            goal.y,
            goal.z,
            global_path.len(),
            path_length(&global_path)
        );
        self.global_path = global_path;
        self.global = GlobalTraj::new(global_traj, now);
        self.goal = Point3::from(goal);
        self.requested_goal = None;
        self.touch_goal = false;
        self.replans = 0;
        Ok(())
    }

    /// 坐标修正使执行轨迹失效；地图系任务目标保持固定，锁存停止状态保留。
    /// # Errors
    /// 非有限位置或全局引导轨迹构造失败。
    pub fn invalidate_localization(&mut self, now: f64, measured: State) -> Result<()> {
        self.local = None;
        self.last_result = None;
        self.touch_goal = false;
        let start = self.global_start(now, Some(measured));
        let path = global_waypoints(start.position, self.goal.coords)?;
        let trajectory =
            plan_global_traj_waypoints(start, &path, self.planner.config().max_velocity)?;
        self.global_path = path;
        self.global = GlobalTraj::new(trajectory, now);
        Ok(())
    }

    pub(crate) fn plan_from_global_traj(
        &mut self,
        now: f64,
        measured: State,
        trials: usize,
        random: bool,
    ) -> bool {
        let start = State {
            acceleration: Vector3::zeros(),
            ..measured
        };
        let count = if random { trials } else { trials.min(1) };
        (0..count).any(|_| self.call_rebound_replan(now, start, true, random))
    }

    pub(crate) fn plan_from_local_traj(
        &mut self,
        now: f64,
        trials: usize,
        new_target: bool,
    ) -> bool {
        let Some(local) = &self.local else {
            return false;
        };
        let sample = local
            .traj
            .eval((now - local.start_time).clamp(0., local.traj.duration()));
        let start = State {
            position: Point3::from(sample.position),
            velocity: sample.velocity,
            acceleration: sample.acceleration,
        };
        self.replans += 1;
        if self.call_rebound_replan(now, start, new_target, false) {
            return true;
        }
        // Only retry ColdStart when attempt 1 used WarmStart (i.e. !new_target && no motion_context).
        if !new_target
            && self.motion_context.is_none()
            && self.call_rebound_replan(now, start, true, false)
        {
            return true;
        }
        (0..trials).any(|_| self.call_rebound_replan(now, start, true, true))
    }

    fn call_rebound_replan(
        &mut self,
        now: f64,
        start: State,
        poly_init: bool,
        random: bool,
    ) -> bool {
        if self.planner.cancelled() {
            return false;
        }
        let horizon = self.horizon(start.position.coords);
        let peers = self.peers_at(now);
        let source = if random {
            InitSource::RandomStart {
                mid: self.random_mid(start.position.coords, horizon.target, &mut rand::rng()),
            }
        } else if !poly_init
            && self.motion_context.is_none()
            && let Some(previous) = &self.local
        {
            InitSource::WarmStart {
                prev: &previous.traj,
                elapsed: now - previous.start_time,
                global: &self.global.traj,
                global_start: self.global.last_glb_t_of_lc_tgt - self.global.start_time,
                global_end: self.global.glb_t_of_lc_tgt - self.global.start_time,
            }
        } else {
            // A stopping prefix has its own endpoint. Seed from its current PVA
            // toward the current local target.
            InitSource::ColdStart
        };
        match self.planner.plan_in_swarm_with_init(
            start,
            horizon.endpoint(),
            &peers,
            source,
            horizon.touch_goal,
        ) {
            Ok(result) => {
                if !self.adopt_plan(result, now, horizon.touch_goal) {
                    return false;
                }
                self.consecutive_failures = 0;
                true
            }
            Err(error) => {
                self.consecutive_failures = self.consecutive_failures.saturating_add(1);
                log::debug!("局部规划失败：{error}");
                false
            }
        }
    }

    pub(crate) fn emergency_stop(&mut self, now: f64, measured: State) {
        if self.motion_context.is_some() {
            let start = Endpoint {
                position: measured.position.coords,
                velocity: measured.velocity,
                acceleration: measured.acceleration,
            };
            if let Some(motion) = crate::motion::stopping_motion(
                start,
                self.map(),
                self.initial_yaw(now),
                self.planner.config(),
            ) {
                let result = PlanResult {
                    trajectory: motion.position.clone(),
                    iterations: 0,
                    planes: vec![],
                };
                if self.install_local(motion.position, motion.yaw, now, false, self.traj_id + 1) {
                    self.traj_id += 1;
                    self.last_result = Some(result);
                }
            } else {
                log::error!("no feasible emergency stop; retaining committed stopping tail");
            }
            return;
        }
        match emergency_stop_traj(measured.position.coords) {
            Ok(traj) => {
                if self.set_local_traj(traj, now, false, self.traj_id + 1) {
                    self.traj_id += 1;
                }
            }
            Err(error) => log::error!("急停轨迹生成失败：{error}"),
        }
    }

    #[must_use]
    pub fn map(&self) -> &GridMap {
        self.planner.map_ref()
    }

    pub fn map_mut(&mut self) -> &mut GridMap {
        self.planner.map_mut()
    }

    pub fn set_route_floor(&mut self, floor: Option<f64>) {
        let wall = floor.map_or(self.configured_wall, |z| {
            Some(firefly_map::VirtualWall {
                ground: self.configured_wall.map_or(z, |w| w.ground.max(z)),
                ceil: self.configured_wall.map_or(f64::INFINITY, |w| w.ceil),
            })
        });
        self.map_mut().set_virtual_wall(wall);
    }

    #[must_use]
    pub fn drone_id(&self) -> i32 {
        self.planner.config().drone_id
    }

    /// 对端检查时与其 `swarm_clearance` 相加的本机期望净距（米）。
    #[must_use]
    pub fn broadcast_des_clearance(&self) -> f64 {
        self.planner.config().swarm_clearance
    }

    /// 顺序起飞就绪（官方 `SEQUENTIAL_START` 的进入条件）：`drone_id ≤ 0`
    /// 恒就绪；否则须已收齐 `0..drone_id` 全部前序机轨迹。
    #[must_use]
    pub const fn sequential_start_ready(&self) -> bool {
        self.have_recv_pre_agent
    }

    /// 按 `agent_id` 更新对端轨迹；自身槽位拒收，前序机全部就绪后允许顺序起飞。
    /// 间距门限为本机 `swarm_clearance` 与对端 `des_clearance` 之和。
    pub fn register_swarm_traj(
        &mut self,
        agent_id: usize,
        traj: Trajectory,
        start_time: f64,
        des_clearance: f64,
    ) {
        if agent_id as i32 == self.drone_id() {
            return;
        }
        if self.swarm.len() <= agent_id {
            self.swarm.resize_with(agent_id + 1, || None);
        }
        self.swarm[agent_id] = Some(SwarmTraj {
            traj,
            start_time,
            des_clearance,
        });
        let need = usize::try_from(self.drone_id()).unwrap_or(usize::MAX);
        if !self.have_recv_pre_agent
            && need >= 1
            && self.swarm.len() >= need
            && (0..need).all(|i| self.swarm[i].is_some())
        {
            self.have_recv_pre_agent = true;
            log::info!("已收齐前序 agent 0..{need} 轨迹，顺序起飞就绪");
        }
    }

    #[must_use]
    pub fn global_path(&self) -> &[Vector3<f64>] {
        &self.global_path
    }

    pub fn planner_mut(&mut self) -> &mut Planner {
        &mut self.planner
    }

    #[must_use]
    pub fn goal(&self) -> Point3<f64> {
        self.goal
    }

    #[must_use]
    pub const fn replans(&self) -> usize {
        self.replans
    }

    #[must_use]
    pub fn local(&self) -> Option<&LocalTraj> {
        self.local.as_ref()
    }

    /// 初始 0 表示尚无可执行轨迹；每次成功入库递增。
    #[must_use]
    pub const fn traj_id(&self) -> u32 {
        self.traj_id
    }

    #[must_use]
    pub fn last_result(&self) -> Option<&PlanResult> {
        self.last_result.as_ref()
    }
    pub(crate) fn modify_in_collision_final_goal(
        &mut self,
        now: f64,
        measured: Option<State>,
    ) -> bool {
        if let Some(requested) = self.requested_goal
            && !self.map().is_occupied_inflated(requested.coords)
        {
            match self.set_goal(now, measured, requested.coords) {
                Ok(()) => return true,
                Err(error) => log::debug!("恢复任务目标时构造全局轨迹失败：{error}"),
            }
        }
        if !self
            .planner
            .map_ref()
            .is_occupied_inflated(self.goal.coords)
        {
            return false;
        }
        let orig_goal = self.goal.coords;
        let step = self.planner.map_ref().resolution() / self.planner.config().max_velocity;
        let mut t = self.global.traj.duration();
        while t > 0.0 {
            let pt = self.global.traj.eval(t).position;
            if !self.planner.map_ref().is_occupied_inflated(pt) {
                let start = self.global_start(now, measured);
                match global_waypoints(start.position, pt) {
                    Ok(new_path) => {
                        let max_vel = self.planner.config().max_velocity;
                        if let Ok(new_global_traj) =
                            plan_global_traj_waypoints(start, &new_path, max_vel)
                        {
                            log::info!(
                                "目标 ({:.2},{:.2},{:.2}) 落入障碍，修正为 ({:.2},{:.2},{:.2})",
                                orig_goal.x,
                                orig_goal.y,
                                orig_goal.z,
                                pt.x,
                                pt.y,
                                pt.z
                            );
                            self.global_path = new_path;
                            self.global = GlobalTraj::new(new_global_traj, now);
                            self.requested_goal.get_or_insert(self.goal);
                            self.goal = Point3::from(pt);
                            return true;
                        }
                        log::debug!("修正点全局轨迹构造失败，继续回扫");
                    }
                    Err(e) => log::debug!("候选修正点不可达（{e}），继续回扫"),
                }
            }
            if t <= step {
                log::error!(
                    "全局路径上找不到任何无碰点，保持障碍内目标 ({:.2},{:.2},{:.2})",
                    orig_goal.x,
                    orig_goal.y,
                    orig_goal.z
                );
                break;
            }
            t -= step;
        }
        false
    }

    pub(crate) fn following_requested_goal(&self) -> bool {
        self.requested_goal.is_none()
    }

    /// 上游 planNextWaypoint 使用 odom P/V 和零加速度；离线无观测时沿执行轨迹取 P/V。
    fn global_start(&self, now: f64, measured: Option<State>) -> Endpoint {
        let (position, velocity) = if let Some(state) = measured {
            (state.position.coords, state.velocity)
        } else if let Some(local) = &self.local {
            let t = (now - local.start_time).clamp(0.0, local.traj.duration());
            let sample = local.traj.eval(t);
            (sample.position, sample.velocity)
        } else {
            let sample = self.global.traj.eval(0.);
            (sample.position, sample.velocity)
        };
        Endpoint {
            position,
            velocity,
            acceleration: Vector3::zeros(),
        }
    }

    pub(crate) fn peers_at(&self, now: f64) -> Vec<firefly_cost::Peer> {
        self.swarm
            .iter()
            .enumerate()
            .filter_map(|(id, entry)| {
                entry.as_ref().map(|peer| {
                    firefly_cost::Peer::new(
                        id,
                        peer.start_time - now,
                        peer.traj.clone(),
                        peer.des_clearance,
                    )
                })
            })
            .collect()
    }

    /// 上游随机中点：整数随机数归一化至 [0,1]，沿水平与垂直方向偏移。
    /// 归一化遵循 Eigen 的零向量语义，不对小位移设置额外退化阈值。
    pub(crate) fn random_mid(
        &self,
        start: Vector3<f64>,
        goal: Vector3<f64>,
        rng: &mut impl rand::Rng,
    ) -> Vector3<f64> {
        let d = start - goal;
        let h = d.cross(&Vector3::z());
        let h = h.try_normalize(0.).unwrap_or(h);
        let v = d.cross(&h);
        let v = v.try_normalize(0.).unwrap_or(v);
        let k = -0.978 / (f64::from(self.consecutive_failures) + 0.989) + 0.989;
        let horizontal = f64::from(rng.random_range(0..=i32::MAX)) / f64::from(i32::MAX);
        let vertical = f64::from(rng.random_range(0..=i32::MAX)) / f64::from(i32::MAX);
        (start + goal) / 2.
            + (horizontal - 0.5) * d.norm() * h * 0.8 * k
            + (vertical - 0.5) * d.norm() * v * 0.4 * k
    }

    /// 检查点生成成功后采用规划结果并递增序号；失败保留当前轨迹与序号。
    pub(crate) fn adopt_plan(
        &mut self,
        mut result: PlanResult,
        now: f64,
        touch_goal: bool,
    ) -> bool {
        if !self.set_local_traj(result.trajectory, now, touch_goal, self.traj_id + 1) {
            return false;
        }
        self.traj_id += 1;
        result.trajectory = self.local.as_ref().unwrap().traj.clone();
        self.last_result = Some(result);
        true
    }

    /// 轨迹与非空检查点一并入库；调用方提供序号，急停轨迹沿用当前序号。
    pub(crate) fn set_local_traj(
        &mut self,
        mut traj: Trajectory,
        now: f64,
        mut touch_goal: bool,
        traj_id: u32,
    ) -> bool {
        let initial_yaw = self.initial_yaw(now);
        let yaw = if let Some(context) = &self.motion_context {
            let Some(motion) = crate::motion::coordinate(
                traj,
                self.map(),
                context,
                initial_yaw,
                self.goal_yaw.filter(|_| touch_goal),
                self.planner.config(),
                2. * self.options.replan_thresh,
                touch_goal,
            ) else {
                log::debug!(
                    "position/yaw proposal has no collision-free, dynamically feasible stopping continuation"
                );
                return false;
            };
            traj = motion.position;
            touch_goal = motion.reaches_goal;
            motion.yaw
        } else {
            let Some(yaw) = crate::motion::yaw_trajectory(
                &traj,
                initial_yaw,
                self.goal_yaw.filter(|_| touch_goal),
            ) else {
                return false;
            };
            yaw
        };
        self.install_local(traj, yaw, now, touch_goal, traj_id)
    }

    fn install_local(
        &mut self,
        traj: Trajectory,
        yaw: Trajectory,
        now: f64,
        touch_goal: bool,
        traj_id: u32,
    ) -> bool {
        let (samples, max_vel) = {
            let cfg = self.planner.config();
            (cfg.constraint_points_per_piece, cfg.max_velocity)
        };
        let scanner = ObstacleScanner::new(self.planner.map_ref())
            .with_samples(samples)
            .with_max_vel(max_vel);
        let Some(points_to_check) =
            scanner.compute_points_to_check(&traj, touch_goal || self.motion_context.is_some())
        else {
            log::warn!("检查点生成失败（采样退化），丢弃本次轨迹");
            return false;
        };
        self.local = Some(LocalTraj {
            traj,
            yaw,
            start_time: now,
            points_to_check,
            traj_id,
        });
        self.touch_goal = touch_goal;
        true
    }

    /// 刷新障碍膨胀层（官方 `clearAndInflateLocalMap` 的监控侧调用）：地图
    /// 可能在本 tick 被深度感知/动态障碍更新，碰撞判定必须基于最新膨胀层。
    pub(crate) fn refresh_inflation(&mut self) {
        self.planner.map_mut().inflate_obstacles();
    }

    /// 执行期碰撞监控（官方 `checkCollisionCallback` 轨迹检查部分）：沿当前
    /// 轨迹检查点只扫 **未来** 采样，返回首个进入膨胀占据区的采样时刻
    /// （相对轨迹起点，秒）；无碰撞或无可执行轨迹返回 `None`。入口以
    /// `traj_id == 0`（无可执行轨迹）短路（官方 `ego_replan_fsm.cpp:307`）。
    ///
    /// 定位与扫描上界见 [`future_scan_range`]。集群间距检查在同一定位上的
    /// 姊妹实现 [`Self::next_swarm_conflict`]。
    ///
    /// 官方 `EXEC_TRAJ` `close_to_current_traj_end`：检查点末端时刻距当前
    /// 不足急停时限（`pts_chk.back.back.t − t_cur < emergency_time`）。
    #[must_use]
    pub(crate) fn close_to_traj_end(&self, t_cur: f64) -> bool {
        let Some(local) = self.local.as_ref() else {
            return false;
        };
        let Some(last_bucket) = local.points_to_check.last() else {
            return false;
        };
        let Some(&(t_end, _)) = last_bucket.last() else {
            return false;
        };
        t_end - t_cur < self.options.emergency_time
    }

    pub(crate) fn next_collision(&self, now: f64) -> Option<f64> {
        if self.traj_id == 0 {
            return None;
        }
        let local = self.local.as_ref()?;
        if local.points_to_check.is_empty() {
            return None;
        }
        let t_cur = now - local.start_time;
        let (i_start, j_start, scan_end) = future_scan_range(
            &local.points_to_check,
            &local.traj,
            t_cur,
            self.touch_goal || self.motion_context.is_some(),
        )?;
        let points = local
            .points_to_check
            .iter()
            .take(scan_end)
            .skip(i_start)
            .flatten()
            .skip(j_start);
        local.first_blocked_chord(self.planner.map_ref(), t_cur, points)
    }

    /// FSM 层 swarm 预测检查（官方 `ego_replan_fsm.cpp` checkCollisionCallback
    /// 的 swarm 段）：沿当前轨迹未来检查点，对每个已登记其他机轨迹取预测位置
    /// （`t_X = t + (my_start_time - other_start_time)`，仅 `0 < t_X <
    /// other.duration` 有效），距离 `< swarm_clearance + des_clearance`
    /// 即冲突。返回 `(agent_id, 冲突检查点时刻（相对轨迹起点，秒））`。
    /// 入口同 [`Self::next_collision`]：`traj_id == 0` 直接短路。
    #[must_use]
    pub(crate) fn next_swarm_conflict(&self, now: f64) -> Option<(usize, f64)> {
        if self.traj_id == 0 {
            return None;
        }
        if self.swarm.iter().all(Option::is_none) {
            return None;
        }
        let local = self.local.as_ref()?;
        if local.points_to_check.is_empty() {
            return None;
        }
        let t_cur = now - local.start_time;
        let (i_start, j_start, scan_end) =
            future_scan_range(&local.points_to_check, &local.traj, t_cur, self.touch_goal)?;
        let clearance = self.planner.config().swarm_clearance;
        for (i, bucket) in local
            .points_to_check
            .iter()
            .enumerate()
            .take(scan_end)
            .skip(i_start)
        {
            let skip = if i == i_start { j_start } else { 0 };
            for (t, p) in bucket.iter().skip(skip) {
                for (id, slot) in self.swarm.iter().enumerate() {
                    let Some(peer) = slot else { continue };
                    let t_x = *t + (local.start_time - peer.start_time);
                    if t_x > 0.0
                        && t_x < peer.traj.duration()
                        && (*p - peer.traj.eval(t_x).position).norm()
                            < clearance + peer.des_clearance
                    {
                        return Some((id, *t));
                    }
                }
            }
        }
        None
    }

    /// 地面高度测量（对照官方 `ego_replan_fsm::measureGroundHeight`）：沿
    /// 当前轨迹取前方 [`GROUND_LOOKAHEAD_DIST`] 米处（`2.0/max_vel` 秒后）
    /// 的采样点，按地图分辨率逐格下降扫描，首个占据体素的 z 即地面高度；
    /// 扫描出图底（官方 `getOccupancy == -1`）仍无占据则失败。无可执行
    /// 轨迹或前方点超出轨迹时长不测量。
    #[must_use]
    pub(crate) fn measure_ground_height(&self, now: f64) -> Option<f64> {
        let local = self.local.as_ref()?;
        let max_vel = self.planner.config().max_velocity;
        let traj_t = (now - local.start_time) + GROUND_LOOKAHEAD_DIST / max_vel;
        if traj_t > local.traj.duration() {
            return None;
        }
        let mut p = local.traj.eval(traj_t).position;
        let map = self.planner.map_ref();
        let reso = map.resolution();
        loop {
            map.index_of(p)?; // 出界即图底：无地面（官方 `getOccupancy == -1`）
            if map.virtual_wall().is_some_and(|w| p.z <= w.ground) {
                return None;
            }
            if map.is_occupied(p) {
                return Some(p.z);
            }
            p.z -= reso;
        }
    }

    /// 局部目标选取（官方 `getLocalTarget`，`planner_manager.cpp:327`）。
    /// 从 `glb_t_of_lc_tgt` 起以 `t_step = planning_horizon/20/max_vel` 步进
    /// 全局时间，取首个距 `start` ≥ `planning_horizon` 的点为局部目标并推进
    /// 簿记；步进到全局终点仍未达到 → 局部目标 = 全局终点、`touch_goal =
    /// true`、`glb_t_of_lc_tgt = start_time + duration`。目标速度：距全局终点
    /// < 刹车距离 `max_vel²/(2·max_acc)` 取零速，否则取全局轨迹在该时刻的
    /// 速度（官方 `local_target_vel`）。入口先将 `last_glb_t_of_lc_tgt =
    /// glb_t_of_lc_tgt`（暖启动内点拼接的段起点）。
    pub(crate) fn horizon(&mut self, start: Vector3<f64>) -> Horizon {
        let max_vel = self.planner.config().max_velocity;
        let max_acc = self.planner.config().max_acceleration;
        let hor = self.options.planning_horizon;
        let g = &mut self.global;
        g.last_glb_t_of_lc_tgt = g.glb_t_of_lc_tgt;
        let t_step = hor / 20.0 / max_vel.max(1e-9);
        let t_end = g.start_time + g.traj.duration();
        let mut t = g.glb_t_of_lc_tgt;
        let mut target = self.goal.coords;
        while t < t_end {
            let pos = g
                .traj
                .eval((t - g.start_time).clamp(0.0, g.traj.duration()))
                .position;
            if (pos - start).norm() >= hor {
                target = pos;
                g.glb_t_of_lc_tgt = t;
                break;
            }
            t += t_step;
        }
        let touch_goal = t - g.start_time >= g.traj.duration() - 1e-5;
        if touch_goal {
            target = self.goal.coords;
            g.glb_t_of_lc_tgt = t_end;
        }
        let end_dist = (self.goal.coords - target).norm();
        let target_vel = if touch_goal {
            self.passage_velocity
        } else if end_dist < max_vel * max_vel / (2.0 * max_acc.max(1e-9)) {
            Vector3::zeros()
        } else {
            g.traj
                .eval((t - g.start_time).clamp(0.0, g.traj.duration()))
                .velocity
        };
        Horizon {
            target,
            target_vel,
            touch_goal,
        }
    }
}

/// 官方 `EGOPlannerManager::EmergencyStop`：head/tail 边界状态全同
/// `[stop_pos, 0, 0]`、中间点即 `stop_pos` 本身、两段各 [`STOP_PIECE_DURATION`]——
/// 全部约束相等 ⇒ 多项式恒为常值，参考跟踪自然刹车悬停。
pub(crate) fn emergency_stop_traj(stop_pos: Vector3<f64>) -> Result<Trajectory> {
    let endpoint = Endpoint {
        position: stop_pos,
        velocity: Vector3::zeros(),
        acceleration: Vector3::zeros(),
    };
    let minco = MincoBuilder::new(SolverOrder::MinimumJerk, endpoint, endpoint).build(
        &[nalgebra::Point3::from(stop_pos)],
        &[STOP_PIECE_DURATION, STOP_PIECE_DURATION],
    )?;
    minco.solve()
}

/// 官方 `EGOPlannerManager::planGlobalTrajWaypoints`（`planner_manager.cpp:425`）：
/// 以任务航点生成时间参数化全局引导；不施加障碍约束。保留起点 PVA，终点
/// 零速零加速；内点为任务航点（`path[0]` 即起点、末端即终点），
/// 段数 = `path.len() - 1`；段时间 = 段长 `/des_vel`（`des_vel = max_vel/1.5`），
/// 迭代 2 次：首轮最大速度超标（> `max_vel`）时 `des_vel /= 1.5` 重生成，
/// 达标或起始速度已超过限值时提前退出。
///
/// # Errors
///
/// 同位置目标使用一秒单段引导，保留起始状态并在终点静止；
/// MINCO 系统奇异才报错。
pub(crate) fn plan_global_traj_waypoints(
    start: Endpoint,
    path: &[Vector3<f64>],
    max_vel: f64,
) -> Result<Trajectory> {
    if path.len() < 2 {
        let endpoint = Endpoint {
            position: start.position,
            velocity: Vector3::zeros(),
            acceleration: Vector3::zeros(),
        };
        let minco =
            MincoBuilder::new(SolverOrder::MinimumJerk, start, endpoint).build(&[], &[1.0])?;
        return minco.solve();
    }
    let inner: Vec<nalgebra::Point3<f64>> = path[1..path.len() - 1]
        .iter()
        .map(|p| nalgebra::Point3::from(*p))
        .collect();
    let goal_end = Endpoint {
        position: *path.last().expect("len >= 2"),
        velocity: Vector3::zeros(),
        acceleration: Vector3::zeros(),
    };
    let mut des_vel = max_vel / 1.5;
    let mut traj = None;
    for _ in 0..2 {
        let mut durations = Vec::with_capacity(path.len() - 1);
        let mut prev = start.position;
        for wp in &path[1..] {
            durations.push((*wp - prev).norm() / des_vel.max(1e-9));
            prev = *wp;
        }
        let minco = MincoBuilder::new(SolverOrder::MinimumJerk, start, goal_end)
            .build(&inner, &durations)?;
        let t = minco.solve()?;
        if crate::planner::Planner::trajectory_max_vel(&t) < max_vel
            || start.velocity.norm() > max_vel
        {
            traj = Some(t);
            break;
        }
        des_vel /= 1.5;
        traj = Some(t);
    }
    Ok(traj.expect("迭代 2 次必有产出"))
}

/// 未来检查点扫描定位（官方 `checkCollisionCallback` 的 i/j 定位与扫描上界）：
/// 返回 `(起始桶, 起始桶内首个未来采样下标, 扫描终点桶排他上界)`；无未来
/// 可扫采样时返回 `None`。已飞过部分不回扫；上界：`touch_goal` 查全程，
/// 否则前 3/4 桶（生成端已按 `two_thirds_id` 截断，此处再留余量）。
pub(crate) fn future_scan_range(
    pts: &PointsToCheck,
    traj: &Trajectory,
    t_cur: f64,
    touch_goal: bool,
) -> Option<(usize, usize, usize)> {
    let mut i_start = piece_index_at(traj, t_cur);
    if i_start >= pts.len() {
        return None;
    }
    let mut j_start = 0usize;
    let mut located = false;
    while i_start < pts.len() && !located {
        for (j, (t, _)) in pts[i_start].iter().enumerate() {
            if *t > t_cur {
                j_start = j;
                located = true;
                break;
            }
        }
        if !located {
            i_start += 1;
        }
    }
    if !located {
        return None;
    }
    let scan_end = if touch_goal {
        pts.len()
    } else {
        pts.len() * 3 / 4
    };
    Some((i_start, j_start, scan_end))
}

/// 官方 `poly_traj::Trajectory::locatePieceIdx` 的段号部分：`t` 所在段
/// 下标（越界夹紧到首/末段；官方还会把 `t` 局部化到段内，此处只要段号）。
pub(crate) fn piece_index_at(traj: &Trajectory, t: f64) -> usize {
    let durations = traj.durations();
    let mut idx = 0;
    let mut remaining = t;
    while idx < durations.len() && remaining > durations[idx] {
        remaining -= durations[idx];
        idx += 1;
    }
    if idx == durations.len() {
        durations.len() - 1
    } else {
        idx
    }
}

pub(crate) fn path_length(points: &[Vector3<f64>]) -> f64 {
    points.windows(2).map(|w| (w[1] - w[0]).norm()).sum()
}

/// 官方 `planNextWaypoint` 的单目标输入：全局引导不承担碰撞验收，
/// 局部 A* / Rebound 与最终连续轨迹检查负责生成可执行参考。
pub(crate) fn global_waypoints(
    start: Vector3<f64>,
    goal: Vector3<f64>,
) -> Result<Vec<Vector3<f64>>> {
    for (name, point) in [("start", start), ("goal", goal)] {
        if point.iter().any(|v| !v.is_finite()) {
            return Err(firefly_error::Error::new(
                firefly_error::ErrorKind::OutOfRange,
                "global waypoint is not finite",
            )
            .with_context(name, format!("{point:?}")));
        }
    }
    Ok(if start == goal {
        vec![start]
    } else {
        vec![start, goal]
    })
}
