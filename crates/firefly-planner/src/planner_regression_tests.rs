use super::*;
use firefly_optimize::Objective;

fn endpoint(position: Vector3<f64>) -> Endpoint {
    Endpoint {
        position,
        velocity: Vector3::zeros(),
        acceleration: Vector3::zeros(),
    }
}

fn planner(config: PlannerConfig) -> Planner {
    Planner::new(
        config,
        firefly_map::GridMapBuilder::new(0.5, [40, 40, 20])
            .build()
            .unwrap(),
    )
}

#[test]
fn assembled_obstacle_cost_matches_independent_upstream_formula() {
    let hard_clearance = 0.18;
    let soft_clearance = 0.55;
    let samples = 5;
    for (hard, soft) in [(10_000., 5000.), (0., 5000.), (10_000., 0.)] {
        let config = PlannerConfig {
            weight_smoothness: 0.,
            weight_time: 0.,
            weight_feasibility: 0.,
            weight_sqrvariance: 0.,
            weight_obstacle: hard,
            weight_obstacle_soft: soft,
            obstacle_clearance: hard_clearance,
            obstacle_clearance_soft: soft_clearance,
            constraint_points_per_piece: samples,
            ..PlannerConfig::default()
        };
        let mut planner = planner(config);
        for distance in [0.05f64, 0.3, 0.8] {
            let state = endpoint(Vector3::new(distance, 0., 0.));
            let m = MincoBuilder::new(SolverOrder::MinimumJerk, state, state)
                .build(&[], &[1.])
                .unwrap();
            let planes = vec![vec![Plane::new(Vector3::zeros(), Vector3::x())]; samples + 1];
            let mut objective =
                planner.build_objective(state, state, planes, &[], 1, samples, true, false, false);
            let actual = objective.evaluate(&Planner::pack(&m));
            let hard_error = (hard_clearance - distance).max(0.);
            let soft_error = (soft_clearance - distance).max(0.);
            // 官方跳过第 0 个约束点：单段 K=5 的积分权重和为 0.9 秒。
            let expected = 0.9
                * (hard * hard_error.powi(3)
                    + soft * 0.0025 * ((1. + soft_error.powi(2) / 0.0025).sqrt() - 1.));
            assert!(
                (actual - expected).abs() < 1e-8 * (1. + expected.abs()),
                "hard={hard} soft={soft} d={distance}: {actual} != {expected}"
            );
        }
    }
}

#[test]
fn acceptance_preserves_optimizer_durations_and_coefficients() {
    let mut planner = planner(PlannerConfig::default());
    let start = endpoint(Vector3::new(2., 2., 2.));
    let end = endpoint(Vector3::new(3., 2., 2.));
    let minco = MincoBuilder::new(SolverOrder::MinimumJerk, start, end)
        .build(&[], &[1.0 / planner.config.max_velocity])
        .unwrap();
    let original = minco.solve().unwrap();
    assert!(Planner::trajectory_max_vel(&original) > planner.config.max_velocity);
    let mut planes = vec![Vec::new(); planner.config.constraint_points_per_piece + 1];
    let FinishCheck::Accept(accepted) = planner.try_finish(&original, true, &mut planes, true)
    else {
        panic!("空图候选应通过上游后检查");
    };
    assert_eq!(accepted.durations(), original.durations());
    assert_eq!(accepted.coefficients(), original.coefficients());
}

#[test]
fn cold_and_warm_plans_preserve_nonzero_terminal_velocity() {
    let mut planner = planner(PlannerConfig::default());
    let start = State {
        position: Point3::new(2., 2., 2.),
        velocity: Vector3::new(0.4, 0., 0.),
        acceleration: Vector3::zeros(),
    };
    let end = Endpoint {
        velocity: Vector3::new(0.6, 0., 0.),
        ..endpoint(Vector3::new(5., 2., 2.))
    };
    let cold = planner
        .plan_with_init(start, end, InitSource::ColdStart, true)
        .unwrap();
    let warm = planner
        .plan_with_init(
            start,
            end,
            InitSource::WarmStart {
                prev: &cold.trajectory,
                elapsed: 0.,
                global: &cold.trajectory,
                global_start: 0.,
                global_end: 0.,
            },
            true,
        )
        .unwrap();
    for result in [cold, warm] {
        let state = result.trajectory.eval(result.trajectory.duration());
        assert!((state.position - end.position).norm() < 1e-7);
        assert!((state.velocity - end.velocity).norm() < 1e-7);
        assert!((state.acceleration - end.acceleration).norm() < 1e-7);
    }
}
