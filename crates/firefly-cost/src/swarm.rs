//! 集群避碰惩罚(官方 `swarmGradCostP`)。
//!
//! 椭球距离 `ellip_dist2 = dz²/a² + (dx²+dy²)/b²`(a=2, b=1,缓解下洗),
//! 避让距离 `CLEARANCE = ((Cw + peer.clearance)·1.5)`(官方对轻微约束违反的补偿),
//! 惩罚 `wei_swarm·max{(CLEARANCE²−ellip_dist2),0}³`。
//! 仅对前 2/3 约束点施力;采样梯形权重 `omg·T/K`。

use firefly_trajectory::{Sample, Trajectory};
use nalgebra::Vector3;

use crate::sampling::{sample_index, trapezoid_weight};
use crate::{Accumulator, Peer, Penalty};

pub struct SwarmPenalty {
    /// 本机集群安全距离 `Cw`(官方 `swarm_clearance`)。
    pub self_clearance: f64,
    /// 椭球 z 轴系数(官方 a = 2.0:z 距离贡献 1/a²,防下洗更严)。
    pub ellipsoid_a: f64,
    /// 椭球 xy 轴系数(官方 b = 1.0)。
    pub ellipsoid_b: f64,
    pub peers: Vec<Peer>,
    pub samples_per_piece: usize,
    /// 前 2/3 截断(`two_thirds_id`);`None` = 不限。
    two_thirds: Option<usize>,
}

impl SwarmPenalty {
    #[must_use]
    pub fn new(self_clearance: f64, ellipsoid_a: f64, ellipsoid_b: f64, peers: Vec<Peer>) -> Self {
        Self {
            self_clearance,
            ellipsoid_a,
            ellipsoid_b,
            peers,
            samples_per_piece: 5,
            two_thirds: None,
        }
    }

    #[must_use]
    pub fn with_samples(mut self, samples: usize) -> Self {
        self.samples_per_piece = samples;
        self
    }

    /// 施加官方前 2/3 截断。
    #[must_use]
    pub fn with_two_thirds(mut self, id: usize) -> Self {
        self.two_thirds = Some(id);
        self
    }
}

impl Penalty for SwarmPenalty {
    fn evaluate(&self, traj: &Trajectory) -> f64 {
        if self.peers.is_empty() {
            return 0.0;
        }
        let k = self.samples_per_piece;
        let mut cost = 0.0;
        for (i, ti) in traj.durations().iter().enumerate() {
            let step = ti / k as f64;
            for j in 0..=k {
                let tau = j as f64 / k as f64;
                if let Some(t) = self.two_thirds
                    && {
                        let idx = sample_index(i, j, k);
                        idx == 0 || idx > t
                    }
                {
                    continue;
                }
                let t_abs: f64 = traj.durations().iter().take(i).sum::<f64>() + tau * ti;
                let s = traj.eval_piece(i, tau * ti);
                let omg = trapezoid_weight(j, k);
                cost += omg * step * self.point_cost(&s, t_abs);
            }
        }
        cost
    }

    fn accumulate(&self, traj: &Trajectory, weight: f64, acc: &mut Accumulator) {
        if self.peers.is_empty() {
            return;
        }
        let k = self.samples_per_piece;
        for (i, ti) in traj.durations().iter().enumerate() {
            let step = ti / k as f64;
            for j in 0..=k {
                let tau = j as f64 / k as f64;
                if let Some(t) = self.two_thirds
                    && {
                        let idx = sample_index(i, j, k);
                        idx == 0 || idx > t
                    }
                {
                    continue;
                }
                let omg = trapezoid_weight(j, k);
                let t_abs: f64 = traj.durations().iter().take(i).sum::<f64>() + tau * ti;
                let s = traj.eval_piece(i, tau * ti);
                // 逐 peer 累加:每个 peer 在同一绝对时刻求值,
                // 时间移动用相对速度(本机 − peer)
                for peer in &self.peers {
                    let ps = peer.sample_at(t_abs);
                    let diff = s.position - ps.position;
                    let c = self.clearance(peer);
                    let excess = c * c - self.d2(diff);
                    if excess <= 0.0 {
                        continue;
                    }
                    let point_cost = excess * excess * excess;
                    let d_p = -6.0 * excess * excess * self.e_mul(diff) * (weight * omg * step);
                    acc.d_f_d_t[i] += weight * omg * point_cost / k as f64;
                    acc.add_absolute(
                        i,
                        tau,
                        *ti,
                        &s,
                        ps.velocity,
                        d_p,
                        Vector3::zeros(),
                        Vector3::zeros(),
                        Vector3::zeros(),
                    );
                }
            }
        }
    }
}

impl SwarmPenalty {
    /// 对照官方 swarmGradCostP；时间梯度分别对应本段及前序段。
    pub(crate) fn grad_cost(
        &self,
        index: usize,
        time: f64,
        sample: &Sample,
        weight: f64,
        min_ellip_dist2: &mut [f64],
    ) -> Option<(f64, Vector3<f64>, f64, f64)> {
        if self.two_thirds.is_some_and(|end| index == 0 || index > end) {
            return None;
        }
        let mut active = false;
        let mut cost = 0.0;
        let mut gradient = Vector3::zeros();
        let mut grad_time = 0.0;
        let mut grad_previous_time = 0.0;
        for (peer, minimum) in self.peers.iter().zip(min_ellip_dist2) {
            let reference = peer.sample_at(time);
            let diff = sample.position - reference.position;
            let clearance = self.clearance(peer);
            let distance2 = self.d2(diff);
            *minimum = minimum.min(distance2);
            let excess = clearance * clearance - distance2;
            if excess > 0.0 {
                active = true;
                cost += weight * excess * excess * excess;
                let grad = weight * 3.0 * excess * excess * (-2.0) * self.e_mul(diff);
                gradient += grad;
                grad_time += grad.dot(&(sample.velocity - reference.velocity));
                grad_previous_time -= grad.dot(&reference.velocity);
            }
        }
        active.then_some((cost, gradient, grad_time, grad_previous_time))
    }

    /// 椭球距离平方:`d² = dz²/a² + (dx²+dy²)/b²`(官方 `ellip_dist2`)。
    fn d2(&self, diff: Vector3<f64>) -> f64 {
        let ia2 = 1.0 / (self.ellipsoid_a * self.ellipsoid_a);
        let ib2 = 1.0 / (self.ellipsoid_b * self.ellipsoid_b);
        diff.z * diff.z * ia2 + (diff.x * diff.x + diff.y * diff.y) * ib2
    }

    /// E·diff(梯度方向因子)
    fn e_mul(&self, diff: Vector3<f64>) -> Vector3<f64> {
        let ia2 = 1.0 / (self.ellipsoid_a * self.ellipsoid_a);
        let ib2 = 1.0 / (self.ellipsoid_b * self.ellipsoid_b);
        Vector3::new(diff.x * ib2, diff.y * ib2, diff.z * ia2)
    }

    /// 避让距离(官方:`CLEARANCE = (swarm_clearance + des_clearance) × 1.5`)。
    fn clearance(&self, peer: &Peer) -> f64 {
        (self.self_clearance + peer.clearance) * 1.5
    }

    fn point_cost(&self, s: &Sample, t_abs: f64) -> f64 {
        self.peers
            .iter()
            .map(|peer| {
                let ps = peer.sample_at(t_abs);
                let c = self.clearance(peer);
                let c2 = c * c;
                let excess = c2 - self.d2(s.position - ps.position);
                if excess <= 0.0 {
                    0.0
                } else {
                    excess * excess * excess
                }
            })
            .sum()
    }
}
