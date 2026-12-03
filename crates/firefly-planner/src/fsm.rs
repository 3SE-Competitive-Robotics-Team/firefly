use crate::{PlannerManager, State};
use firefly_error::Result;
use nalgebra::Vector3;

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ExecState {
    Init,
    WaitTarget,
    SequentialStart,
    GenNewTraj,
    ReplanTraj,
    ExecTraj,
    EmergencyStop,
}

#[allow(clippy::struct_excessive_bools)]
#[derive(Debug, Default)]
pub struct TickReport {
    pub replanned: bool,
    pub finished: bool,
    pub collision: bool,
    pub emergency_stop: bool,
    pub ground_height: Option<f64>,
}

#[derive(Clone, Copy, PartialEq, Eq)]
enum GoalProgress {
    Waiting,
    Active,
    Finished,
}

#[derive(Clone, Copy, PartialEq, Eq)]
enum Attempt {
    First,
    Retry,
}

#[derive(Clone, Copy, PartialEq, Eq)]
enum StopPolicy {
    Recoverable,
    Latched,
    Mandatory,
}

pub struct ReplanFsm {
    pub(crate) generation: u64,
    pub(crate) manager: PlannerManager,
    state: ExecState,
    attempt: Attempt,
    goal: GoalProgress,
    have_new_target: bool,
    stop_policy: StopPolicy,
    escape_emergency: bool,
}

impl ReplanFsm {
    #[must_use]
    pub fn new(manager: PlannerManager) -> Self {
        Self {
            generation: 0,
            manager,
            state: ExecState::Init,
            attempt: Attempt::First,
            goal: GoalProgress::Waiting,
            have_new_target: false,
            stop_policy: StopPolicy::Recoverable,
            escape_emergency: true,
        }
    }
    #[must_use]
    pub const fn state(&self) -> ExecState {
        self.state
    }
    #[must_use]
    pub const fn manager(&self) -> &PlannerManager {
        &self.manager
    }
    pub const fn manager_mut(&mut self) -> &mut PlannerManager {
        &mut self.manager
    }
    #[must_use]
    pub const fn has_target(&self) -> bool {
        matches!(self.goal, GoalProgress::Active)
    }
    #[must_use]
    pub const fn is_finished(&self) -> bool {
        matches!(self.goal, GoalProgress::Finished)
    }
    #[must_use]
    pub const fn is_mandatory_stopped(&self) -> bool {
        matches!(self.stop_policy, StopPolicy::Mandatory)
    }
    #[must_use]
    pub const fn is_emergency(&self) -> bool {
        matches!(self.state, ExecState::EmergencyStop)
    }
    fn change_state(&mut self, state: ExecState) {
        self.attempt = if self.state == state {
            Attempt::Retry
        } else {
            Attempt::First
        };
        self.state = state;
    }
    /// 设置目标并触发规划任务。
    /// # Errors
    /// 全局引导生成失败时保持当前任务。
    pub fn set_goal(
        &mut self,
        now: f64,
        measured: Option<State>,
        goal: Vector3<f64>,
    ) -> Result<()> {
        if self.is_mandatory_stopped() {
            return Ok(());
        }
        let changed = (goal - self.manager.goal().coords).norm() >= 1e-6;
        self.manager.set_goal(now, measured, goal)?;
        if changed {
            self.generation = self.generation.wrapping_add(1);
        }
        self.goal = GoalProgress::Active;
        self.have_new_target |= changed;
        if changed && matches!(self.state, ExecState::ExecTraj) {
            self.change_state(ExecState::ReplanTraj);
        }
        Ok(())
    }

    /// Replan when the terminal heading or direction of passage changes at a fixed point.
    pub fn set_goal_motion(&mut self, yaw: Option<f64>, outgoing: Option<Vector3<f64>>) -> bool {
        if self.is_mandatory_stopped() || !self.manager.set_goal_motion(yaw, outgoing) {
            return false;
        }
        self.generation = self.generation.wrapping_add(1);
        self.goal = GoalProgress::Active;
        self.have_new_target = true;
        if matches!(self.state, ExecState::ExecTraj | ExecState::WaitTarget) {
            self.change_state(ExecState::GenNewTraj);
        }
        true
    }
    /// # Errors
    /// 新坐标快照无法生成全局引导。
    pub fn invalidate_localization(&mut self, now: f64, measured: State) -> Result<()> {
        self.generation = self.generation.wrapping_add(1);
        self.manager.invalidate_localization(now, measured)?;
        if !self.is_mandatory_stopped()
            && matches!(
                self.state,
                ExecState::ExecTraj | ExecState::ReplanTraj | ExecState::GenNewTraj
            )
        {
            self.change_state(ExecState::GenNewTraj);
        }
        Ok(())
    }
    pub(crate) fn request_emergency(&mut self) {
        self.generation = self.generation.wrapping_add(1);
        self.change_state(ExecState::EmergencyStop);
    }
    pub fn mandatory_stop(&mut self) {
        self.stop_policy = StopPolicy::Mandatory;
        self.request_emergency();
    }
    pub fn trigger_emergency_stop_disable_failsafe(&mut self) {
        if !self.is_mandatory_stopped() {
            self.stop_policy = StopPolicy::Latched;
        }
        self.request_emergency();
    }
    /// 对照 execFSMCallback：一次回调只执行当前状态的分支。
    #[must_use]
    pub fn exec_tick(&mut self, now: f64, measured: Option<State>) -> TickReport {
        self.exec_tick_inner(now, measured, false)
    }

    /// Advance execution without running the optimizer. Pair with `PlanningWorker::tick`.
    #[must_use]
    pub fn exec_tick_deferred(&mut self, now: f64, measured: Option<State>) -> TickReport {
        self.exec_tick_inner(now, measured, true)
    }

    fn exec_tick_inner(&mut self, now: f64, measured: Option<State>, deferred: bool) -> TickReport {
        let mut report = TickReport::default();
        match self.state {
            ExecState::Init => {
                if measured.is_some() {
                    self.change_state(ExecState::WaitTarget);
                }
            }
            ExecState::WaitTarget => {
                if self.has_target() {
                    self.change_state(ExecState::SequentialStart);
                }
            }
            ExecState::SequentialStart | ExecState::GenNewTraj => {
                if deferred {
                    return report;
                }
                if (self.state == ExecState::GenNewTraj || self.manager.sequential_start_ready())
                    && let Some(measured) = measured
                {
                    if self.manager.plan_from_global_traj(
                        now,
                        measured,
                        10,
                        self.attempt == Attempt::Retry,
                    ) {
                        self.have_new_target = false;
                        report.replanned = true;
                        self.escape_emergency = true;
                        self.change_state(ExecState::ExecTraj);
                    } else {
                        self.change_state(self.state);
                    }
                }
            }
            ExecState::ReplanTraj => {
                if deferred {
                    return report;
                }
                if self.plan_from_local(now) {
                    report.replanned = true;
                    self.change_state(ExecState::ExecTraj);
                } else {
                    self.change_state(ExecState::ReplanTraj);
                }
            }
            ExecState::ExecTraj => {
                self.manager.refresh_inflation();
                if self.manager.modify_in_collision_final_goal(now, measured) {
                    self.generation = self.generation.wrapping_add(1);
                    self.have_new_target = true;
                    self.change_state(ExecState::ReplanTraj);
                } else if let Some(local) = self.manager.local() {
                    let elapsed = (now - local.start_time).min(local.traj.duration());
                    let remaining = local.traj.duration() - elapsed;
                    // Finish an accepted terminal curve within its last replan interval.
                    let finishing =
                        self.manager.touch_goal && remaining <= self.manager.options.replan_thresh;
                    if elapsed > local.traj.duration() - 1e-2 && self.manager.touch_goal {
                        if self.manager.following_requested_goal() {
                            self.goal = GoalProgress::Finished;
                            report.finished = true;
                            self.change_state(ExecState::WaitTarget);
                        }
                    } else if (elapsed > self.manager.options.replan_thresh && !finishing)
                        || (!self.manager.touch_goal && self.manager.close_to_traj_end(elapsed))
                    {
                        self.change_state(ExecState::ReplanTraj);
                    }
                }
            }
            ExecState::EmergencyStop => {
                if self.escape_emergency {
                    if let Some(measured) = measured {
                        self.manager.emergency_stop(now, measured);
                        report.replanned = true;
                    }
                } else if self.stop_policy == StopPolicy::Recoverable
                    && measured.is_some_and(|s| {
                        s.velocity.norm() < self.manager.options.emergency_recover_speed
                    })
                {
                    self.change_state(ExecState::GenNewTraj);
                }
                self.escape_emergency = false;
            }
        }
        report.emergency_stop = self.is_emergency();
        report
    }
    fn plan_from_local(&mut self, now: f64) -> bool {
        let result = self
            .manager
            .plan_from_local_traj(now, 1, self.have_new_target);
        self.have_new_target = false;
        result
    }
    /// 对照 checkCollisionCallback，安全检查有独立的 20Hz 调用入口。
    #[must_use]
    pub fn safety_tick(&mut self, now: f64, _measured: Option<State>) -> TickReport {
        self.safety_tick_inner(now, false)
    }

    /// Collision decisions never wait for a solve. An imminent collision cancels the task.
    #[must_use]
    pub fn safety_tick_deferred(&mut self, now: f64) -> TickReport {
        self.safety_tick_inner(now, true)
    }

    fn safety_tick_inner(&mut self, now: f64, deferred: bool) -> TickReport {
        let mut report = TickReport {
            ground_height: self.manager.measure_ground_height(now),
            ..TickReport::default()
        };
        if self.state == ExecState::WaitTarget
            || self.manager.traj_id() == 0
            || (deferred && self.is_emergency())
        {
            return report;
        }
        self.manager.refresh_inflation();
        let hit = match (
            self.manager.next_collision(now),
            self.manager.next_swarm_conflict(now),
        ) {
            (Some(obstacle), Some((_, peer))) => Some(obstacle.min(peer)),
            (Some(hit), None) | (None, Some((_, hit))) => Some(hit),
            (None, None) => None,
        };
        if let Some(hit) = hit {
            report.collision = true;
            let elapsed = self
                .manager
                .local()
                .map_or(0.0, |local| now - local.start_time);
            if !deferred && self.plan_from_local(now) {
                report.replanned = true;
                self.change_state(ExecState::ExecTraj);
            } else if hit - elapsed < self.manager.options.emergency_time {
                self.request_emergency();
            } else {
                self.change_state(ExecState::ReplanTraj);
            }
        }
        report.emergency_stop = self.is_emergency();
        report
    }

    pub(crate) fn solve_kind(&self, measured: Option<State>) -> Option<crate::worker::SolveKind> {
        use crate::worker::SolveKind;
        match self.state {
            ExecState::SequentialStart | ExecState::GenNewTraj
                if self.state == ExecState::GenNewTraj || self.manager.sequential_start_ready() =>
            {
                measured.map(|state| SolveKind::Global(state, self.attempt == Attempt::Retry))
            }
            ExecState::ReplanTraj => Some(SolveKind::Local(self.have_new_target)),
            _ => None,
        }
    }

    pub(crate) fn replan_from_measured(&mut self) {
        self.change_state(ExecState::GenNewTraj);
    }

    pub(crate) fn solve_finished(&mut self, success: bool) {
        if success {
            self.have_new_target = false;
            self.escape_emergency = true;
            self.change_state(ExecState::ExecTraj);
        } else {
            self.change_state(self.state);
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{ManagerOptions, Planner, PlannerConfig};
    use firefly_map::GridMapBuilder;
    use firefly_trajectory::{Endpoint, MincoBuilder, SolverOrder};
    use nalgebra::Point3;

    fn measured() -> State {
        State {
            position: Point3::new(1.0, 1.0, 1.0),
            velocity: Vector3::zeros(),
            acceleration: Vector3::zeros(),
        }
    }
    fn fsm() -> ReplanFsm {
        let planner = Planner::new(
            PlannerConfig::default(),
            GridMapBuilder::new(0.5, [16, 16, 12]).build().unwrap(),
        );
        ReplanFsm::new(
            PlannerManager::with_planner(
                planner,
                ManagerOptions::default(),
                measured().position.coords,
                Vector3::new(5.0, 1.0, 1.0),
            )
            .unwrap(),
        )
    }
    fn start(fsm: &mut ReplanFsm) {
        fsm.set_goal(0.0, Some(measured()), Vector3::new(5.0, 1.0, 1.0))
            .unwrap();
        assert_eq!(fsm.state(), ExecState::Init);
        assert!(!fsm.exec_tick(0.0, None).replanned);
        assert_eq!(fsm.state(), ExecState::Init);
        let _ = fsm.exec_tick(0.01, Some(measured()));
        assert_eq!(fsm.state(), ExecState::WaitTarget);
        let _ = fsm.exec_tick(0.02, Some(measured()));
        assert_eq!(fsm.state(), ExecState::SequentialStart);
        assert!(fsm.manager.local().is_none());
        assert!(fsm.exec_tick(0.03, Some(measured())).replanned);
        assert_eq!(fsm.state(), ExecState::ExecTraj);
    }
    #[test]
    fn localization_update_preserves_upstream_wait_and_emergency_states() {
        let mut fsm = fsm();
        fsm.invalidate_localization(0.0, measured()).unwrap();
        assert_eq!(fsm.state(), ExecState::Init);
        let _ = fsm.exec_tick(0.01, Some(measured()));
        fsm.invalidate_localization(0.02, measured()).unwrap();
        assert_eq!(fsm.state(), ExecState::WaitTarget);
        assert!(!fsm.exec_tick(0.03, Some(measured())).replanned);
        assert!(!fsm.has_target());
        assert!(fsm.manager().local().is_none());
        fsm.goal = GoalProgress::Finished;
        fsm.invalidate_localization(0.04, measured()).unwrap();
        assert!(fsm.is_finished());
        fsm.trigger_emergency_stop_disable_failsafe();
        fsm.invalidate_localization(0.06, measured()).unwrap();
        assert_eq!(fsm.state(), ExecState::EmergencyStop);
    }
    #[test]
    fn localization_update_replans_active_task() {
        let mut fsm = fsm();
        start(&mut fsm);
        fsm.invalidate_localization(0.1, measured()).unwrap();
        assert_eq!(fsm.state(), ExecState::GenNewTraj);
        assert!(fsm.manager().local().is_none());
        assert!(fsm.exec_tick(0.11, Some(measured())).replanned);
    }
    #[test]
    fn callbacks_keep_upstream_state_boundaries() {
        let mut fsm = fsm();
        start(&mut fsm);
        let id = fsm.manager.traj_id();
        let report = fsm.exec_tick(1.04, Some(measured()));
        assert!(!report.replanned);
        assert_eq!(fsm.state(), ExecState::ReplanTraj);
        assert_eq!(fsm.manager.traj_id(), id);
        assert!(fsm.exec_tick(1.05, Some(measured())).replanned);
        assert_eq!(fsm.state(), ExecState::ExecTraj);
        assert_eq!(fsm.manager.traj_id(), id + 1);
    }
    #[test]
    fn retarget_keeps_previous_trajectory_until_new_result() {
        let mut fsm = fsm();
        start(&mut fsm);
        let id = fsm.manager.traj_id();
        fsm.set_goal(0.2, Some(measured()), Vector3::new(4.0, 2.0, 1.0))
            .unwrap();
        assert_eq!(fsm.state(), ExecState::ReplanTraj);
        assert_eq!(fsm.manager.local().unwrap().traj_id, id);
        assert!(fsm.exec_tick(0.21, Some(measured())).replanned);
        assert_eq!(fsm.manager.traj_id(), id + 1);
    }
    #[test]
    fn first_generation_retries_ten_times_then_uses_random_initialization() {
        let mut fsm = fsm();
        let endpoint = Endpoint {
            position: measured().position.coords,
            velocity: Vector3::zeros(),
            acceleration: Vector3::zeros(),
        };
        let peer = MincoBuilder::new(SolverOrder::MinimumJerk, endpoint, endpoint)
            .build(&[], &[30.0])
            .unwrap()
            .solve()
            .unwrap();
        fsm.manager.register_swarm_traj(1, peer, 0.0, 0.5);
        fsm.set_goal(0.0, Some(measured()), Vector3::new(5.0, 1.0, 1.0))
            .unwrap();
        let _ = fsm.exec_tick(0.0, Some(measured()));
        let _ = fsm.exec_tick(0.01, Some(measured()));
        assert!(!fsm.exec_tick(0.02, Some(measured())).replanned);
        assert_eq!(fsm.state(), ExecState::SequentialStart);
        assert_eq!(fsm.manager.consecutive_failures, 10);
        assert!(!fsm.exec_tick(0.03, Some(measured())).replanned);
        assert_eq!(fsm.manager.consecutive_failures, 20);
    }
    #[test]
    fn emergency_transition_and_recovery_take_separate_callbacks() {
        let mut fsm = fsm();
        start(&mut fsm);
        let id = fsm.manager.traj_id();
        fsm.request_emergency();
        assert_eq!(fsm.manager.traj_id(), id);
        assert!(fsm.exec_tick(0.2, Some(measured())).emergency_stop);
        assert_eq!(fsm.manager.traj_id(), id + 1);
        let report = fsm.exec_tick(0.21, Some(measured()));
        assert!(!report.replanned);
        assert_eq!(fsm.state(), ExecState::GenNewTraj);
        assert!(fsm.exec_tick(0.22, Some(measured())).replanned);
        assert_eq!(fsm.state(), ExecState::ExecTraj);
    }
}
