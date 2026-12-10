use firefly_trajectory::{Sample, Trajectory};
use nalgebra::Vector3;

use crate::{
    Accumulator, FeasibilityPenalty, FormationPenalty, ObstaclePenalty, Penalty, SmoothnessPenalty,
    SwarmPenalty,
};

/// MINCO 联合目标的具体参数；所有采样项使用同一个 K。
///
/// `formation` 是 formation 工作区的可选项，默认关闭；其余执行顺序对应 `main_ws`。
/// 时间项在伴随传播完成后由调用方按 `VirtualTGradCost` 加入。
pub struct MincoCost {
    pub samples_per_piece: usize,
    pub weight_smoothness: f64,
    pub weight_time: f64,
    pub obstacle: Option<(f64, ObstaclePenalty)>,
    pub swarm: Option<(f64, SwarmPenalty)>,
    pub feasibility: Option<(f64, FeasibilityPenalty)>,
    pub weight_sqrvariance: f64,
    pub formation: Option<(f64, FormationPenalty)>,
}

impl Default for MincoCost {
    fn default() -> Self {
        Self {
            samples_per_piece: 5,
            weight_smoothness: 0.0,
            weight_time: 0.0,
            obstacle: None,
            swarm: None,
            feasibility: None,
            weight_sqrvariance: 0.0,
            formation: None,
        }
    }
}

impl MincoCost {
    /// 对照 `initAndGetSmoothnessGradCost2PT` / `MinJerkOpt::initGradCost`。
    /// 单遍融合计算 jerk 能量、显式时间梯度和系数梯度，按列连续访存。
    #[allow(clippy::many_single_char_names)]
    pub fn init_and_get_smoothness_grad_cost(
        &self,
        traj: &Trajectory,
        acc: &mut Accumulator,
    ) -> f64 {
        let pieces = traj.pieces();
        acc.reset(pieces);
        let b = traj.coefficients();
        let nrows = b.nrows();
        let b_data = b.as_slice();
        let grad_c = acc.d_f_d_c.as_mut_slice();
        let grad_t = acc.d_f_d_t.as_mut_slice();
        let w = self.weight_smoothness;
        let mut cost = 0.0;
        for (i, &t) in traj.durations().as_slice().iter().enumerate() {
            let base = 6 * i;
            let t2 = t * t;
            let t3 = t2 * t;
            let t4 = t2 * t2;
            let t5 = t4 * t;
            let mut c3_sq = 0.0;
            let mut c4_sq = 0.0;
            let mut c5_sq = 0.0;
            let mut c4_c3 = 0.0;
            let mut c5_c3 = 0.0;
            let mut c5_c4 = 0.0;
            for dim in 0..3 {
                let off = dim * nrows + base;
                let c3 = b_data[off + 3];
                let c4 = b_data[off + 4];
                let c5 = b_data[off + 5];
                c3_sq += c3 * c3;
                c4_sq += c4 * c4;
                c5_sq += c5 * c5;
                c4_c3 += c4 * c3;
                c5_c3 += c5 * c3;
                c5_c4 += c5 * c4;
                grad_c[off + 3] = w * (72.0 * c3 * t + 144.0 * c4 * t2 + 240.0 * c5 * t3);
                grad_c[off + 4] = w * (144.0 * c3 * t2 + 384.0 * c4 * t3 + 720.0 * c5 * t4);
                grad_c[off + 5] = w * (240.0 * c3 * t3 + 720.0 * c4 * t4 + 1440.0 * c5 * t5);
            }
            cost += 36.0 * c3_sq * t
                + 144.0 * c4_c3 * t2
                + 192.0 * c4_sq * t3
                + 240.0 * c5_c3 * t3
                + 720.0 * c5_c4 * t4
                + 720.0 * c5_sq * t5;
            grad_t[i] = w
                * (36.0 * c3_sq
                    + 288.0 * c4_c3 * t
                    + 576.0 * c4_sq * t2
                    + 720.0 * c5_c3 * t2
                    + 2880.0 * c5_c4 * t3
                    + 3600.0 * c5_sq * t4);
        }
        w * cost
    }

    /// 对照 `addPVAJGradCost2CT`，输出障碍、集群、可行性、Uniform、可选队形代价。
    /// `points` 是 N·K+1 唯一约束点，段边界由后一段 j=0 覆盖。
    #[fastrace::trace]
    #[allow(
        clippy::many_single_char_names,
        clippy::similar_names,
        clippy::too_many_lines
    )]
    pub fn add_pvaj_grad_cost(
        &self,
        traj: &Trajectory,
        acc: &mut Accumulator,
        points: &mut Vec<Vector3<f64>>,
        min_ellip_dist2: &mut Vec<f64>,
    ) -> [f64; 5] {
        min_ellip_dist2.resize(
            self.swarm.as_ref().map_or(0, |(_, p)| p.peers.len()),
            f64::MAX,
        );
        min_ellip_dist2.fill(f64::MAX);
        let n = traj.pieces();
        let k = self.samples_per_piece;
        let inv_k = 1.0 / k as f64;
        let n_points = n * k + 1;
        points.resize(n_points, Vector3::zeros());
        let need_uniform = self.weight_sqrvariance != 0.0;
        if need_uniform {
            acc.uniform_vel.clear();
            acc.uniform_vel.reserve(n * (k + 1));
        }
        let coeff_data = traj.coefficients().as_slice();
        let nrows = traj.coefficients().nrows();
        let durations = traj.durations().as_slice();
        let mut costs = [0.0; 5];
        let mut i_dp = 0;
        let mut time = 0.0;
        let formation_frame = self.formation.as_ref().map(|(_, penalty)| penalty.frame());
        let has_swarm = self.swarm.is_some();
        let has_formation = formation_frame.is_some();
        for (i, &dur) in durations.iter().enumerate() {
            let base = i * 6;
            let cx = &coeff_data[base..base + 6];
            let cy = &coeff_data[nrows + base..nrows + base + 6];
            let cz = &coeff_data[2 * nrows + base..2 * nrows + base + 6];
            let step = dur * inv_k;
            let mut s1 = 0.0;
            for j in 0..=k {
                let s2 = s1 * s1;
                let s3 = s2 * s1;
                let s4 = s2 * s2;
                let s5 = s4 * s1;
                let beta0 = [1.0, s1, s2, s3, s4, s5];
                let pos = Vector3::new(
                    cx[0] + s1 * (cx[1] + s1 * (cx[2] + s1 * (cx[3] + s1 * (cx[4] + s1 * cx[5])))),
                    cy[0] + s1 * (cy[1] + s1 * (cy[2] + s1 * (cy[3] + s1 * (cy[4] + s1 * cy[5])))),
                    cz[0] + s1 * (cz[1] + s1 * (cz[2] + s1 * (cz[3] + s1 * (cz[4] + s1 * cz[5])))),
                );
                let vel = Vector3::new(
                    cx[1]
                        + s1 * (2.0 * cx[2]
                            + s1 * (3.0 * cx[3] + s1 * (4.0 * cx[4] + s1 * 5.0 * cx[5]))),
                    cy[1]
                        + s1 * (2.0 * cy[2]
                            + s1 * (3.0 * cy[3] + s1 * (4.0 * cy[4] + s1 * 5.0 * cy[5]))),
                    cz[1]
                        + s1 * (2.0 * cz[2]
                            + s1 * (3.0 * cz[3] + s1 * (4.0 * cz[4] + s1 * 5.0 * cz[5]))),
                );
                let acc_v = Vector3::new(
                    2.0 * cx[2] + s1 * (6.0 * cx[3] + s1 * (12.0 * cx[4] + s1 * 20.0 * cx[5])),
                    2.0 * cy[2] + s1 * (6.0 * cy[3] + s1 * (12.0 * cy[4] + s1 * 20.0 * cy[5])),
                    2.0 * cz[2] + s1 * (6.0 * cz[3] + s1 * (12.0 * cz[4] + s1 * 20.0 * cz[5])),
                );
                let jerk = Vector3::new(
                    6.0 * cx[3] + 24.0 * s1 * cx[4] + 60.0 * s2 * cx[5],
                    6.0 * cy[3] + 24.0 * s1 * cy[4] + 60.0 * s2 * cy[5],
                    6.0 * cz[3] + 24.0 * s1 * cz[4] + 60.0 * s2 * cz[5],
                );
                let alpha = inv_k * j as f64;
                let omg = if j == 0 || j == k { 0.5 } else { 1.0 };
                let omg_step = omg * step;
                points[i_dp] = pos;
                if need_uniform {
                    acc.uniform_vel.push(vel);
                }

                if let Some((weight, penalty)) = &self.obstacle
                    && let Some((costp, gradp)) = penalty.grad_cost(i_dp, pos)
                {
                    let costp = *weight * costp;
                    let gradp = *weight * gradp;
                    acc.add_coefficient_gradient_from(i, 0, &beta0, omg_step * gradp);
                    let grad_viola_pt = alpha * gradp.dot(&vel);
                    acc.d_f_d_t[i] += omg * (costp * inv_k + step * grad_viola_pt);
                    costs[0] += omg_step * costp;
                }
                if has_swarm || has_formation {
                    let snap = Vector3::new(
                        24.0 * cx[4] + 120.0 * s1 * cx[5],
                        24.0 * cy[4] + 120.0 * s1 * cy[5],
                        24.0 * cz[4] + 120.0 * s1 * cz[5],
                    );
                    let s = Sample {
                        position: pos,
                        velocity: vel,
                        acceleration: acc_v,
                        jerk,
                        snap,
                    };
                    if let Some((weight, penalty)) = &self.swarm
                        && let Some((costp, gradp, gradt, grad_prev_t)) = penalty.grad_cost(
                            i_dp,
                            time + step * j as f64,
                            &s,
                            *weight,
                            min_ellip_dist2,
                        )
                    {
                        acc.add_coefficient_gradient_from(i, 0, &beta0, omg_step * gradp);
                        let grad_viola_pt = alpha * gradt;
                        acc.d_f_d_t[i] += omg * (costp * inv_k + step * grad_viola_pt);
                        for previous in 0..i {
                            acc.d_f_d_t[previous] += omg_step * grad_prev_t;
                        }
                        costs[1] += omg_step * costp;
                    }
                    if let Some((weight, penalty)) = &self.formation
                        && let Some(frame) = &formation_frame
                        && let Some((costp, gradp, gradt, grad_prev_t)) =
                            penalty.grad_cost(i_dp, time + step * j as f64, &s, frame)
                    {
                        acc.add_coefficient_gradient_from(i, 0, &beta0, omg_step * *weight * gradp);
                        acc.d_f_d_t[i] += omg * *weight * (costp * inv_k + step * alpha * gradt);
                        for previous in 0..i {
                            acc.d_f_d_t[previous] += omg_step * *weight * grad_prev_t;
                        }
                        costs[4] += omg_step * *weight * costp;
                    }
                }
                if let Some((weight, penalty)) = &self.feasibility {
                    if let Some((costv, gradv)) =
                        crate::feasibility::grad_cost(vel, penalty.max_velocity, *weight)
                    {
                        let beta1 = [1.0, 2.0 * s1, 3.0 * s2, 4.0 * s3, 5.0 * s4];
                        acc.add_coefficient_gradient_from(i, 1, &beta1, omg_step * gradv);
                        let grad_viola_vt = alpha * gradv.dot(&acc_v);
                        acc.d_f_d_t[i] += omg * (costv * inv_k + step * grad_viola_vt);
                        costs[2] += omg_step * costv;
                    }
                    if let Some((costa, grada)) =
                        crate::feasibility::grad_cost(acc_v, penalty.max_acceleration, *weight)
                    {
                        let beta2 = [2.0, 6.0 * s1, 12.0 * s2, 20.0 * s3];
                        acc.add_coefficient_gradient_from(i, 2, &beta2, omg_step * grada);
                        let grad_viola_at = alpha * grada.dot(&jerk);
                        acc.d_f_d_t[i] += omg * (costa * inv_k + step * grad_viola_at);
                        costs[2] += omg_step * costa;
                    }
                    if let Some((costj, gradj)) =
                        crate::feasibility::grad_cost(jerk, penalty.max_jerk, *weight)
                    {
                        let snap = Vector3::new(
                            24.0 * cx[4] + 120.0 * s1 * cx[5],
                            24.0 * cy[4] + 120.0 * s1 * cy[5],
                            24.0 * cz[4] + 120.0 * s1 * cz[5],
                        );
                        let beta3 = [6.0, 24.0 * s1, 60.0 * s2];
                        acc.add_coefficient_gradient_from(i, 3, &beta3, omg_step * gradj);
                        let grad_viola_jt = alpha * gradj.dot(&snap);
                        acc.d_f_d_t[i] += omg * (costj * inv_k + step * grad_viola_jt);
                        costs[2] += omg_step * costj;
                    }
                }
                s1 += step;
                if j != k || i == n - 1 {
                    i_dp += 1;
                }
            }
            time += dur;
        }

        if need_uniform {
            let variance = self.compute_distance_sqr_variance(points, &mut acc.uniform_gdp);
            i_dp = 0;
            let mut sample_idx = 0;
            for (i, &dur) in durations.iter().enumerate() {
                let step = dur * inv_k;
                let mut s1 = 0.0;
                for j in 0..=k {
                    let s2 = s1 * s1;
                    let s3 = s2 * s1;
                    let s4 = s2 * s2;
                    let s5 = s4 * s1;
                    let beta0 = [1.0, s1, s2, s3, s4, s5];
                    let alpha = inv_k * j as f64;
                    let omg = if j == 0 || j == k { 0.5 } else { 1.0 };
                    let gdp = acc.uniform_gdp[i_dp];
                    let vel = acc.uniform_vel[sample_idx];
                    acc.add_coefficient_gradient_from(i, 0, &beta0, omg * gdp);
                    acc.d_f_d_t[i] += omg * alpha * gdp.dot(&vel);
                    s1 += step;
                    sample_idx += 1;
                    if j != k || i == n - 1 {
                        i_dp += 1;
                    }
                }
            }
            costs[3] += variance;
        }
        costs
    }

    /// 零分配计算 `distanceSqrVarianceWithGradCost2p`，原地写入 `gdp_out`。
    #[allow(clippy::many_single_char_names)]
    fn compute_distance_sqr_variance(
        &self,
        points: &[Vector3<f64>],
        gdp_out: &mut Vec<Vector3<f64>>,
    ) -> f64 {
        let n_pts = points.len();
        let n = n_pts - 1;
        let inv_n = 1.0 / n as f64;
        let scale_g = self.weight_sqrvariance * (4.0 * inv_n);
        gdp_out.clear();
        gdp_out.resize(n_pts, Vector3::zeros());
        let mut dquarsum = 0.0;
        for i in 0..n {
            let dp = points[i + 1] - points[i];
            let dsqr = dp.norm_squared();
            dquarsum += dsqr * dsqr;
            let term = (scale_g * dsqr) * dp;
            gdp_out[i] -= term;
            gdp_out[i + 1] += term;
        }
        self.weight_sqrvariance * (dquarsum * inv_n)
    }

    /// 独立代价实现，用于与联合回调比较。
    #[must_use]
    pub fn evaluate(&self, traj: &Trajectory) -> f64 {
        let mut cost = self.weight_smoothness * SmoothnessPenalty.evaluate(traj)
            + self.weight_time * traj.duration();
        if let Some((weight, penalty)) = &self.obstacle {
            cost += weight * penalty.evaluate(traj);
        }
        if let Some((weight, penalty)) = &self.swarm {
            cost += weight * penalty.evaluate(traj);
        }
        if let Some((weight, penalty)) = &self.feasibility {
            cost += weight * penalty.evaluate(traj);
        }
        cost += self.weight_sqrvariance
            * crate::UniformPenalty::new()
                .with_samples(self.samples_per_piece)
                .evaluate(traj);
        if let Some((weight, penalty)) = &self.formation {
            cost += weight * penalty.evaluate(traj);
        }
        cost
    }

    /// 独立偏导实现，时间项在此按显式时间偏导加入。
    pub fn gradient_into(&self, traj: &Trajectory, acc: &mut Accumulator) {
        acc.reset(traj.pieces());
        SmoothnessPenalty.accumulate(traj, self.weight_smoothness, acc);
        crate::TimePenalty.accumulate(traj, self.weight_time, acc);
        if let Some((weight, penalty)) = &self.obstacle {
            penalty.accumulate(traj, *weight, acc);
        }
        if let Some((weight, penalty)) = &self.swarm {
            penalty.accumulate(traj, *weight, acc);
        }
        if let Some((weight, penalty)) = &self.feasibility {
            penalty.accumulate(traj, *weight, acc);
        }
        crate::UniformPenalty::new()
            .with_samples(self.samples_per_piece)
            .accumulate(traj, self.weight_sqrvariance, acc);
        if let Some((weight, penalty)) = &self.formation {
            penalty.accumulate(traj, *weight, acc);
        }
    }
}
