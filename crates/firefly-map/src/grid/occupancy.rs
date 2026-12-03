use super::{GridMap, VirtualWall, VoxelState};
use nalgebra::Vector3;

impl GridMap {
    pub(crate) fn replace_field(&mut self, field: Option<crate::field::FixedField>) {
        self.field = field;
        self.touch();
    }

    fn field_occupied(&self, global: [i64; 3]) -> bool {
        self.field
            .as_ref()
            .is_some_and(|field| field.geometry.is_occupied(global))
    }

    pub(super) fn external_blocked(&self, global: [i64; 3]) -> bool {
        self.sensor_occupied(global)
            || self
                .field
                .as_ref()
                .is_some_and(|field| field.clearance.is_occupied(global))
    }

    /// Install collision clearance and ray evidence from the same sensor generation.
    /// Fixed obstacles use this grid's own inflation. Sensor clearance is queried directly.
    pub fn set_online_snapshot(
        &mut self,
        collision: crate::CollisionSnapshot,
        evidence: crate::ObservedSpace,
    ) {
        self.observations = Some(evidence);
        if self
            .collision
            .as_ref()
            .is_none_or(|old| !old.shares_data(&collision))
        {
            self.collision = Some(collision);
            self.touch();
        }
    }

    /// Query a point in this view at a measurement time, including observed surface age.
    #[must_use]
    pub fn cell_at(
        &self,
        point: Vector3<f64>,
        at: f64,
        max_age: std::time::Duration,
    ) -> Option<crate::CellSample> {
        if !point.iter().all(|v| v.is_finite()) {
            return None;
        }
        let g = self.window_global(point)?;
        Some(crate::CellSample {
            fixed_occupied: self.field_occupied(g) || self.prior.contains(&g),
            online: self
                .observations
                .as_ref()
                .map_or(crate::OnlineState::OutsideCoverage, |o| {
                    o.sample(point, at, max_age)
                }),
            collision: self.is_occupied_inflated(point),
        })
    }

    pub(super) fn sensor_occupied(&self, global: [i64; 3]) -> bool {
        self.collision
            .as_ref()
            .is_some_and(|snapshot| snapshot.is_occupied(global))
    }
    /// 写入派生占据状态；自由或未知不能覆盖固定先验。
    pub fn set_state(&mut self, idx: [usize; 3], state: VoxelState) {
        let g = self.global_index(idx);
        let a = self.occ_addr(g);
        let occupied = state == VoxelState::Occupied || self.prior.contains(&g);
        if self.occupancy[a] != occupied {
            self.occupancy[a] = occupied;
            self.mark_inflation_dirty(a);
        }
    }
    /// 二值占据查询；未知状态按自由处理。
    #[must_use]
    pub fn state(&self, idx: [usize; 3]) -> VoxelState {
        let global = self.global_index(idx);
        let occ = self.field_occupied(global)
            || self.sensor_occupied(global)
            || self.occupancy[self.occ_addr(global)];
        if occ {
            VoxelState::Occupied
        } else {
            VoxelState::Free
        }
    }

    /// Visit each occupied window index once, clipped to the half-open box `[low, end)`.
    pub fn visit_occupied(
        &self,
        low: [usize; 3],
        end: [usize; 3],
        mut visit: impl FnMut([usize; 3]),
    ) {
        let end = std::array::from_fn(|i| end[i].min(self.dims[i]));
        if (0..3).any(|i| low[i] >= end[i]) {
            return;
        }
        if self.occupancy.is_known_uniform(false) {
            let to_local = |global: [i64; 3]| {
                std::array::from_fn(|i| (global[i] - self.bounds.low[i]) as usize)
            };
            let (start, stop) = (self.global_index(low), self.global_index(end));
            if let Some(snapshot) = &self.collision {
                snapshot.visit_occupied(start, stop, |global| visit(to_local(global)));
            }
            if let Some(field) = &self.field {
                field.geometry.visit_occupied(start, stop, |global| {
                    if !self.sensor_occupied(global) {
                        visit(to_local(global));
                    }
                });
            }
            return;
        }
        for x in low[0]..end[0] {
            for y in low[1]..end[1] {
                for z in low[2]..end[2] {
                    if self.state([x, y, z]) == VoxelState::Occupied {
                        visit([x, y, z]);
                    }
                }
            }
        }
    }

    /// 清除当前派生占据，保留世界锚定先验与虚拟墙。
    pub fn clear_observations(&mut self) {
        self.collision = None;
        self.observations = None;
        self.occupancy.fill(false);
        self.inflate.fill(0);
        self.inflation_rebuild = true;
        let prior: Vec<_> = self
            .prior
            .iter()
            .filter_map(|g| self.window_index(*g))
            .collect();
        for idx in prior {
            self.set_state(idx, VoxelState::Occupied);
        }
        self.touch();
        self.inflate_obstacles();
    }

    /// 登记不可由在线观测清除的场地占据体素。
    pub fn set_prior_occupied(&mut self, idx: [usize; 3]) {
        let global = self.global_index(idx);
        self.set_prior_global_occupied(global);
    }

    /// Register world-anchored prior cells, including cells outside the current window.
    /// Rolling the window restores those cells through the same protected prior layer.
    pub fn set_prior_global_occupied(&mut self, global: [i64; 3]) {
        std::sync::Arc::make_mut(&mut self.prior).insert(global);
        if let Some(index) = self.window_index(global) {
            self.set_state(index, VoxelState::Occupied);
        }
    }

    /// 为已构建实例注入虚拟墙（覆盖已有配置，影响膨胀查询语义）。
    pub fn set_virtual_wall(&mut self, wall: impl Into<Option<VirtualWall>>) {
        let wall = wall.into();
        if self.virtual_wall != wall {
            self.virtual_wall = wall;
            self.touch();
        }
    }

    #[must_use]
    pub fn virtual_wall(&self) -> Option<VirtualWall> {
        self.virtual_wall
    }

    /// 官方 `getOccupancy(pos)`：虚拟墙命中视为占据；窗口外视为自由
    /// （官方 `!isInBuf → 0`）；否则读取派生占据状态。
    #[must_use]
    pub fn is_occupied(&self, p: Vector3<f64>) -> bool {
        if self.virtual_wall.is_some_and(|w| w.blocks(p.z)) {
            return true;
        }
        let Some(g) = self.window_global(p) else {
            return false;
        };
        self.field_occupied(g) || self.sensor_occupied(g) || self.occupancy[self.occ_addr(g)]
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::grid::{GridMapBuilder, VoxelState};

    fn unknown_evidence() -> crate::ObservedSpace {
        crate::ObservedSpace::from_voxels(
            1.,
            crate::VoxelBox::centered([0; 3], [1; 3]).unwrap(),
            [],
        )
        .unwrap()
    }

    #[test]
    fn occupied_window_matches_scalar_queries_after_rolling_and_adding_priors() {
        let mut map = GridMapBuilder::new(1., [150, 10, 8])
            .with_obstacles_inflation(0.)
            .build()
            .unwrap();
        map.move_ring_buffer(Vector3::new(1., 2., -1.));
        let snapshot = crate::CollisionSnapshot::from_runs(
            [-70, -6, -4],
            [137, 13, 6],
            [([-68, -4, -4], [4, 1, 0]), ([-13, -1, -1], [77, 3, 2])],
        );
        map.set_online_snapshot(snapshot, unknown_evidence());
        let compare = |map: &GridMap| {
            for (low, end) in [
                ([0; 3], [usize::MAX; 3]),
                ([6, 1, 2], [125, 7, 6]),
                ([149, 0, 0], [150, 10, 8]),
                ([5; 3], [5; 3]),
                ([usize::MAX; 3], [1; 3]),
            ] {
                let mut expected = Vec::new();
                for x in low[0]..end[0].min(map.dims()[0]) {
                    for y in low[1]..end[1].min(map.dims()[1]) {
                        for z in low[2]..end[2].min(map.dims()[2]) {
                            if map.state([x, y, z]) == VoxelState::Occupied {
                                expected.push([x, y, z]);
                            }
                        }
                    }
                }
                let mut actual = Vec::new();
                map.visit_occupied(low, end, |index| actual.push(index));
                actual.sort_unstable();
                assert_eq!(actual, expected);
            }
        };
        compare(&map);
        map.set_prior_occupied([149, 2, 3]);
        map.set_state([15, 2, 2], VoxelState::Occupied);
        compare(&map);
        map.clear_observations();
        compare(&map);
    }

    #[test]
    fn sensor_snapshot_replaces_observations_and_preserves_prior_and_solver_view() {
        use crate::CollisionSnapshot;
        let mut map = GridMapBuilder::new(1., [6; 3])
            .with_obstacles_inflation(0.)
            .build()
            .unwrap();
        map.set_prior_occupied([1; 3]);
        let source = CollisionSnapshot::from_runs([0; 3], [6; 3], [([2; 3], [4; 3])]);
        map.set_online_snapshot(source.clone(), unknown_evidence());
        map.inflate_obstacles();
        let revision = map.revision();
        map.set_online_snapshot(source, unknown_evidence());
        assert_eq!(map.revision(), revision);
        let solver = map.clone();
        for x in 0..6 {
            for y in 0..6 {
                for z in 0..6 {
                    let index = [x, y, z];
                    let occupied = index == [1; 3] || index.iter().all(|v| (2..4).contains(v));
                    let point = Vector3::from(index.map(|v| v as f64 + 0.5));
                    assert_eq!(map.is_occupied(point), occupied);
                    assert_eq!(map.is_occupied_inflated(point), occupied);
                    assert_eq!(map.is_inflated(index), occupied);
                    assert_eq!(map.inflate_at(index) > 0, occupied);
                    let mask = map.inflated_neighborhood_mask(index);
                    for dx in -1..=1 {
                        for dy in -1..=1 {
                            for dz in -1..=1 {
                                let near = [x as i32 + dx, y as i32 + dy, z as i32 + dz];
                                let expected = near.iter().all(|v| (0..6).contains(v))
                                    && map.is_occupied_inflated(Vector3::from(
                                        near.map(|v| f64::from(v) + 0.5),
                                    ));
                                let bit = ((dx + 1) * 3 + (dy + 1)) * 3 + (dz + 1);
                                assert_eq!(mask & (1 << bit) != 0, expected);
                            }
                        }
                    }
                }
            }
        }
        map.set_online_snapshot(
            CollisionSnapshot::from_runs([0; 3], [6; 3], []),
            unknown_evidence(),
        );
        assert!(!map.is_occupied_inflated(Vector3::repeat(2.5)));
        assert!(map.is_occupied_inflated(Vector3::repeat(1.5)));
        assert!(solver.is_occupied_inflated(Vector3::repeat(2.5)));
        map.set_online_snapshot(solver.collision.clone().unwrap(), unknown_evidence());
        map.move_ring_buffer(Vector3::new(12., 3., 3.));
        map.move_ring_buffer(Vector3::repeat(3.));
        assert!(map.is_occupied_inflated(Vector3::repeat(2.5)));
        map.clear_observations();
        assert!(!map.is_occupied_inflated(Vector3::repeat(2.5)));
        assert!(map.is_occupied_inflated(Vector3::repeat(1.5)));
        assert!(solver.is_occupied_inflated(Vector3::repeat(2.5)));
    }

    #[test]
    fn correction_clears_sensor_obstacles_but_preserves_world_prior() {
        let mut map = GridMapBuilder::new(0.1, [20; 3]).build().unwrap();
        map.set_prior_occupied([2, 2, 2]);
        map.set_state([15, 15, 15], VoxelState::Occupied);
        map.inflate_obstacles();
        map.clear_observations();
        assert_eq!(map.state([2, 2, 2]), VoxelState::Occupied);
        assert_eq!(map.state([15, 15, 15]), VoxelState::Free);
        assert_eq!(map.inflate_at([15, 15, 15]), 0);
        assert!(map.inflate_at([2, 2, 2]) > 0);
    }

    #[test]
    fn index_and_state_mapping() {
        let g = GridMapBuilder::new(0.5, [4, 4, 4]).build().unwrap();
        let p = Vector3::new(0.25, 0.75, 1.25);
        assert_eq!(g.index_of(p), Some([0, 1, 2]));
        let mut g = GridMapBuilder::new(0.5, [4, 4, 4]).build().unwrap();
        let idx = g.index_of(p).unwrap();
        g.set_state(idx, VoxelState::Occupied);
        assert!(g.is_occupied(p));
        assert_eq!(g.state(idx), VoxelState::Occupied);
        g.set_state(idx, VoxelState::Free);
        assert_eq!(g.state(idx), VoxelState::Free);
        assert!(!g.is_occupied(p));
    }

    /// 窗口外视为自由（官方 getOccupancy `!isInBuf → 0`）；虚拟墙例外，
    /// 世界系物理约束在窗口外仍生效。
    #[test]
    fn out_of_window_is_free_unless_virtual_wall() {
        let m = GridMapBuilder::new(1.0, [4, 4, 4])
            .with_virtual_wall(f64::NEG_INFINITY, 2.0)
            .build()
            .unwrap();
        assert!(!m.is_occupied(Vector3::new(100.0, 0.0, 0.5)));
        assert!(!m.is_occupied_inflated(Vector3::new(-50.0, 0.0, 0.5)));
        assert!(m.is_occupied(Vector3::new(100.0, 0.0, 2.5)));
    }

    /// 地图 z∈[0,5)，虚拟墙 ground=1.0 / ceil=3.0：三档验证三个查询接口。
    #[test]
    fn virtual_wall_blocks_floor_and_ceiling() {
        let mut m = GridMapBuilder::new(0.5, [10, 10, 10])
            .with_virtual_wall(1.0, 3.0)
            .with_obstacles_inflation(0.6)
            .build()
            .unwrap();
        m.set_state([8, 8, 4], VoxelState::Occupied);
        m.inflate_obstacles();
        let below = Vector3::new(1.0, 1.0, 0.25); // 带内自由区但 z ≤ ground
        let above = Vector3::new(1.0, 1.0, 4.75); // 带内自由区但 z ≥ ceil
        let inside = Vector3::new(1.0, 1.0, 2.0); // 带内自由区
        assert!(m.is_occupied(below));
        assert!(m.is_occupied(above));
        assert!(!m.is_occupied(inside));
        assert!(m.is_occupied(Vector3::new(4.25, 4.25, 2.25)));
        assert!(m.is_occupied_inflated(below));
        assert!(m.is_occupied_inflated(above));
        assert!(!m.is_occupied_inflated(inside));
        assert!(m.is_inflated([5, 5, 0]));
        assert!(m.is_inflated([5, 5, 9])); // 中心 4.75 ≥ ceil
        assert!(!m.is_inflated([5, 5, 4])); // 中心 2.25 在带内且非膨胀层
    }

    #[test]
    fn no_virtual_wall_matches_plain_queries() {
        let mut plain = GridMapBuilder::new(0.5, [10, 10, 10])
            .with_obstacles_inflation(0.6)
            .build()
            .unwrap();
        assert_eq!(plain.virtual_wall(), None);
        plain.set_state([5, 5, 0], VoxelState::Occupied);
        plain.inflate_obstacles();
        for z in [0.25, 1.0, 2.5, 4.75] {
            let p = Vector3::new(4.25, 4.25, z);
            assert!(!plain.is_occupied(p));
            assert!(!plain.is_occupied_inflated(p));
        }
        assert!(!plain.is_inflated([5, 5, 9]));
        plain.set_virtual_wall(VirtualWall {
            ground: f64::NEG_INFINITY,
            ceil: 1.0,
        });
        assert_eq!(plain.virtual_wall().map(|w| w.ceil), Some(1.0));
        assert!(plain.is_occupied(Vector3::new(4.25, 4.25, 2.5)));
        assert!(plain.is_occupied_inflated(Vector3::new(4.25, 4.25, 2.5)));
        assert!(!plain.is_occupied(Vector3::new(4.25, 4.25, 0.25)));
    }
}
