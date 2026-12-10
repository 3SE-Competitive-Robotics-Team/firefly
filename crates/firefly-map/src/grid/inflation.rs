use super::window::wrap_index;
use super::{GRID_MAP_OBS_FLAG, GridMap};
use nalgebra::Vector3;

/// 环形缓冲轴坐标加一个 ±1 偏移（单侧回绕）。
#[inline]
fn wrap_offset(coord: usize, delta: i32, size: usize) -> usize {
    let mut v = coord as i32 + delta;
    if v < 0 {
        v += size as i32;
    } else if v >= size as i32 {
        v -= size as i32;
    }
    v as usize
}

impl GridMap {
    /// Constructed clearance in voxel steps (0..=4), after resolution adjustment.
    #[must_use]
    pub fn inflation_steps(&self) -> i32 {
        self.inf_grid
    }

    /// 占据/膨胀状态版本号加一。占据状态或虚拟墙发生变化时调用。
    pub(super) fn touch(&mut self) {
        self.revision = self.revision.wrapping_add(1);
    }

    pub(super) fn mark_inflation_dirty(&mut self, address: usize) {
        self.touch();
        if !self.inflation_pending[address] {
            self.inflation_pending[address] = true;
            self.inflation_dirty.push(address);
        }
    }

    /// 以 `center` 为中心的 3×3×3 膨胀占用位掩码（含虚拟墙；越界格视为不阻挡）。
    ///
    /// 位序：`((di+1)*3+(dj+1))*3+(dk+1)`，`di/dj/dk ∈ {-1,0,1}`。
    #[inline]
    #[must_use]
    pub fn inflated_neighborhood_mask(&self, center: [usize; 3]) -> u32 {
        let dims = self.dims;
        let g = self.global_index(center);
        let c = [
            wrap_index(g[0], self.inf_ring_origin[0], self.inf_dims[0] as i64),
            wrap_index(g[1], self.inf_ring_origin[1], self.inf_dims[1] as i64),
            wrap_index(g[2], self.inf_ring_origin[2], self.inf_dims[2] as i64),
        ];
        // 虚拟墙只依赖 z：先算三层的阻挡状态，避免 27 次浮点换算。
        let mut wall_blocked = [false; 3];
        if let Some(wall) = self.virtual_wall {
            for (slot, dk) in (-1i32..=1).enumerate() {
                let cz = self.world_origin.z
                    + (g[2] + i64::from(dk)) as f64 * self.resolution
                    + 0.5 * self.resolution;
                wall_blocked[slot] = wall.blocks(cz);
            }
        }
        let sx = [
            wrap_offset(c[0], -1, self.inf_dims[0]),
            c[0],
            wrap_offset(c[0], 1, self.inf_dims[0]),
        ];
        let sy = [
            wrap_offset(c[1], -1, self.inf_dims[1]),
            c[1],
            wrap_offset(c[1], 1, self.inf_dims[1]),
        ];
        let sz = [
            wrap_offset(c[2], -1, self.inf_dims[2]),
            c[2],
            wrap_offset(c[2], 1, self.inf_dims[2]),
        ];
        let stride_x = self.inf_dims[1] * self.inf_dims[2];
        let stride_y = self.inf_dims[2];
        let has_external = self.collision.is_some() || self.field.is_some();
        let wall_mask = u32::from(wall_blocked[0])
            | (u32::from(wall_blocked[1]) << 1)
            | (u32::from(wall_blocked[2]) << 2);
        let z_valid_mask = u32::from(center[2] > 0) | 2 | (u32::from(center[2] + 1 < dims[2]) << 2);
        let mut out = 0u32;
        for di in -1i32..=1 {
            let nx = center[0] as i32 + di;
            if nx < 0 || nx >= dims[0] as i32 {
                continue;
            }
            let plane = sx[(di + 1) as usize] * stride_x;
            let gx = g[0] + i64::from(di);
            for dj in -1i32..=1 {
                let ny = center[1] as i32 + dj;
                if ny < 0 || ny >= dims[1] as i32 {
                    continue;
                }
                let row = plane + sy[(dj + 1) as usize] * stride_y;
                let dir_base = ((di + 1) * 3 + (dj + 1)) as usize * 3;
                let mut col_mask = wall_mask
                    | self
                        .inflate
                        .nonzero_triple(row + sz[0], row + sz[1], row + sz[2]);
                if has_external {
                    let gy = g[1] + i64::from(dj);
                    let mut rem = z_valid_mask & !col_mask;
                    while rem != 0 {
                        let slot = rem.trailing_zeros() as usize;
                        rem &= rem - 1;
                        if self.external_blocked([gx, gy, g[2] + slot as i64 - 1]) {
                            col_mask |= 1 << slot;
                        }
                    }
                }
                out |= (col_mask & z_valid_mask) << dir_base;
            }
        }
        out
    }

    #[must_use]
    pub fn inflate_at(&self, idx: [usize; 3]) -> u16 {
        let global = self.global_index(idx);
        let count = self.inflate[self.inf_addr(global)];
        if self.sensor_occupied(global)
            || self
                .field
                .as_ref()
                .is_some_and(|f| f.geometry.is_occupied(global))
        {
            count.max(GRID_MAP_OBS_FLAG + 1)
        } else if self.external_blocked(global) {
            count.max(1)
        } else {
            count
        }
    }

    #[must_use]
    pub fn is_inflated(&self, idx: [usize; 3]) -> bool {
        let g = self.global_index(idx);
        if let Some(wall) = self.virtual_wall {
            let cz = self.world_origin.z + (g[2] as f64 + 0.5) * self.resolution;
            if wall.blocks(cz) {
                return true;
            }
        }
        self.external_blocked(g) || self.inflate[self.inf_addr(g)] > 0
    }

    /// 位置是否落在膨胀层内（官方 `getInflateOccupancy(pos)`：虚拟墙命中视为
    /// 占据，膨胀窗口外视为非膨胀）。
    #[must_use]
    pub fn is_occupied_inflated(&self, p: Vector3<f64>) -> bool {
        if self.virtual_wall.is_some_and(|w| w.blocks(p.z)) {
            return true;
        }
        let g = self.pos_to_global_index(p);
        if !self.in_inf_window(g) {
            return false;
        }
        self.external_blocked(g) || self.inflate[self.inf_addr(g)] > 0
    }

    /// 膨胀计数缓冲增量更新（对照 `grid_map.h:259-300` `changeInfBuf`）。
    /// `dir=true` 加障碍：自身 `+GRID_MAP_OBS_FLAG`，周围 `inf_grid` 格内每个 `+1`；
    /// `dir=false` 移除障碍：反向减；膨胀窗口外的邻域跳过。
    pub fn change_inf_buf(&mut self, dir: bool, idx: [usize; 3]) {
        self.inflation_rebuild = true;
        self.change_inf_buf_global(dir, self.global_index(idx), true);
    }

    /// 按全局索引更新一个障碍源及其邻域的膨胀计数。
    pub(super) fn change_inf_buf_global(&mut self, dir: bool, g: [i64; 3], track: bool) {
        if track {
            self.touch();
        }
        let step = self.inf_grid;
        let center = self.inf_addr(g);
        if dir {
            self.inflate[center] = self.inflate[center].saturating_add(GRID_MAP_OBS_FLAG);
        } else {
            self.inflate[center] = self.inflate[center].saturating_sub(GRID_MAP_OBS_FLAG);
        }
        for di in -step..=step {
            for dj in -step..=step {
                for dk in -step..=step {
                    let gn = [
                        g[0] + i64::from(di),
                        g[1] + i64::from(dj),
                        g[2] + i64::from(dk),
                    ];
                    if !self.in_inf_window(gn) {
                        continue;
                    }
                    let l = self.inf_addr(gn);
                    if dir {
                        self.inflate[l] = self.inflate[l].saturating_add(1);
                    } else {
                        self.inflate[l] = self.inflate[l].saturating_sub(1);
                    }
                }
            }
        }
    }

    /// 同步膨胀层（官方 `clearAndInflateLocalMap` 的膨胀步骤，计数语义；步长为构造期确定的 `inf_grid`）。
    /// 每个占据体素 `+GRID_MAP_OBS_FLAG`（自身）并周围 `inf_grid` 格内 `+1`，多障碍叠加计数。
    /// 只更新占据状态变化体素的邻域；清空观测或直接编辑计数后全量重建。
    /// 同步前同一体素的多次变化合并为最终状态，未变化的障碍不重复膨胀。
    pub fn inflate_obstacles(&mut self) {
        if self.inflated_revision == self.revision {
            return;
        }
        if self.inflation_rebuild {
            self.inflate.fill(0);
            for address in 0..self.occupancy.len() {
                if self.occupancy[address] {
                    self.change_inf_buf_global(true, self.addr_global(address), false);
                }
            }
            self.inflation_rebuild = false;
        } else {
            for i in 0..self.inflation_dirty.len() {
                let address = self.inflation_dirty[i];
                let g = self.addr_global(address);
                let occupied = self.occupancy[address];
                let inflated = self.inflate[self.inf_addr(g)] >= GRID_MAP_OBS_FLAG;
                if occupied != inflated {
                    self.change_inf_buf_global(occupied, g, false);
                }
            }
        }
        for address in self.inflation_dirty.drain(..) {
            self.inflation_pending[address] = false;
        }
        self.inflated_revision = self.revision;
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::grid::{GridMapBuilder, VoxelState};

    /// 逐目标格独立统计 Chebyshev 邻域内的障碍，覆盖膨胀窗口外沿。
    fn assert_inflation_counts(map: &GridMap) {
        let mut obstacles = Vec::new();
        for x in 0..map.dims[0] {
            for y in 0..map.dims[1] {
                for z in 0..map.dims[2] {
                    if map.state([x, y, z]) == VoxelState::Occupied {
                        obstacles.push(map.global_index([x, y, z]));
                    }
                }
            }
        }
        for x in map.inf_bounds.low[0]..map.inf_bounds.end[0] {
            for y in map.inf_bounds.low[1]..map.inf_bounds.end[1] {
                for z in map.inf_bounds.low[2]..map.inf_bounds.end[2] {
                    let g = [x, y, z];
                    let mut expected = 0;
                    for obstacle in &obstacles {
                        if (0..3)
                            .all(|axis| (g[axis] - obstacle[axis]).abs() <= i64::from(map.inf_grid))
                        {
                            expected += 1;
                        }
                        if g == *obstacle {
                            expected += GRID_MAP_OBS_FLAG;
                        }
                    }
                    assert_eq!(map.inflate[map.inf_addr(g)], expected, "voxel {g:?}");
                }
            }
        }
    }

    #[test]
    fn rolling_occupancy_and_inflation_match_world_voxels() {
        use std::collections::HashSet;

        let priors = [[0, 0, 0], [-1, 1, -1], [7, 4, 2]];
        for dims in [[4, 4, 4], [5, 4, 3], [1, 3, 2]] {
            let mut map = GridMapBuilder::new(1.0, dims).build().unwrap();
            let mut obstacles = HashSet::new();
            for global in priors {
                map.set_prior_global_occupied(global);
            }
            for x in 0..dims[0] {
                for y in 0..dims[1] {
                    for z in 0..dims[2] {
                        if (x + y + z) % 3 != 1 {
                            map.set_state([x, y, z], VoxelState::Occupied);
                            obstacles.insert([x, y, z].map(|v| v as i64));
                        }
                    }
                }
            }

            let mut previous_low = [0; 3];
            for low in [
                [0; 3],
                [1, 0, 0],
                [0, 0, 0],
                [-1, 1, -1],
                [1, 2, 0],
                [100_000, -9, 7],
                [4, 3, 1],
                [0; 3],
            ] {
                // Make a pending edit in the outgoing window immediately before each move.
                map.set_state([0; 3], VoxelState::Occupied);
                obstacles.insert(previous_low);
                let end: [i64; 3] = std::array::from_fn(|i| low[i] + dims[i] as i64);
                let covered = |cell: &[i64; 3]| (0..3).all(|i| (low[i]..end[i]).contains(&cell[i]));
                obstacles.retain(covered);
                obstacles.extend(priors.into_iter().filter(covered));
                let center: [f64; 3] =
                    std::array::from_fn(|i| (low[i] + (dims[i] / 2) as i64) as f64);
                map.move_ring_buffer(Vector3::from(center));
                for x in low[0]..end[0] {
                    for y in low[1]..end[1] {
                        for z in low[2]..end[2] {
                            let global = [x, y, z];
                            let index = map.window_index(global).expect("in the reference window");
                            assert_eq!(map.global_index(index), global);
                            assert_eq!(
                                map.state(index) == VoxelState::Occupied,
                                obstacles.contains(&global),
                                "dims {dims:?}, low {low:?}, voxel {global:?}"
                            );
                        }
                    }
                }
                for axis in 0..3 {
                    let mut outside = low;
                    outside[axis] = end[axis];
                    assert_eq!(map.window_index(outside), None);
                }
                assert_inflation_counts(&map);
                previous_low = low;
            }
        }
    }

    #[test]
    fn sparse_inflation_coalesces_threshold_crossings() {
        let mut map = GridMapBuilder::new(1.0, [8, 8, 8]).build().unwrap();
        map.set_state([3, 3, 3], VoxelState::Occupied);
        map.set_state([4, 3, 3], VoxelState::Occupied);
        map.inflate_obstacles();
        for _ in 0..100 {
            map.set_state([3, 3, 3], VoxelState::Free);
            map.set_state([3, 3, 3], VoxelState::Occupied);
        }
        assert_eq!(map.inflation_dirty.len(), 1);
        map.set_state([3, 3, 3], VoxelState::Free);
        map.set_state([0, 0, 0], VoxelState::Occupied);
        map.inflate_obstacles();
        assert_eq!(map.inflation_dirty, [] as [usize; 0]);
        assert!(map.inflation_pending.iter().all(|pending| !pending));
        assert_inflation_counts(&map);
        let counts = map.inflate.clone();
        map.inflate_obstacles();
        assert_eq!(map.inflate, counts);
    }

    #[test]
    fn sparse_inflation_matches_geometry_across_window_changes() {
        for radius in [0.0, 1.0, 4.0] {
            let mut map = GridMapBuilder::new(1.0, [8, 8, 8])
                .with_obstacles_inflation(radius)
                .build()
                .unwrap();
            map.set_prior_occupied([2, 2, 2]);
            for round in 0..12 {
                for i in 0..40 {
                    let index = [(i * 3 + round) % 8, (i * 5 + round) % 8, i % 8];
                    map.set_state(index, VoxelState::Occupied);
                    if i % 3 == 0 {
                        map.set_state(index, VoxelState::Free);
                    }
                }
                let centers = [
                    [5.0, 4.0, 4.0],
                    [5.0, 3.0, 4.0],
                    [5.0, 3.0, 5.0],
                    [4.0, 4.0, 4.0],
                    [4.0, 4.0, 4.0],
                    [-10.0, 4.0, 4.0],
                    [-9.0, 3.0, 5.0],
                    [4.0, 4.0, 4.0],
                    [5.0, 5.0, 5.0],
                    [6.0, 6.0, 6.0],
                    [4.0, 4.0, 4.0],
                    [4.0, 4.0, 4.0],
                ];
                map.move_ring_buffer(Vector3::from(centers[round]));
                map.inflate_obstacles();
                assert_inflation_counts(&map);
                if round % 4 == 0 {
                    map.clear_observations();
                    assert_inflation_counts(&map);
                }
            }
        }
    }

    #[test]
    fn inflate_skips_recompute_when_map_unchanged() {
        let mut map = GridMapBuilder::new(0.5, [20, 20, 8]).build().unwrap();
        map.set_state([5, 5, 2], VoxelState::Occupied);
        map.inflate_obstacles();
        let mut snap = Vec::new();
        for z in 0..8 {
            for y in 0..20 {
                for x in 0..20 {
                    snap.push(map.inflate_at([x, y, z]));
                }
            }
        }
        map.inflate_obstacles();
        let mut snap2 = Vec::new();
        for z in 0..8 {
            for y in 0..20 {
                for x in 0..20 {
                    snap2.push(map.inflate_at([x, y, z]));
                }
            }
        }
        assert_eq!(snap, snap2);
        map.set_state([5, 5, 2], VoxelState::Occupied);
        map.inflate_obstacles();
        let mut snap3 = Vec::new();
        for z in 0..8 {
            for y in 0..20 {
                for x in 0..20 {
                    snap3.push(map.inflate_at([x, y, z]));
                }
            }
        }
        assert_eq!(snap, snap3);
        map.set_state([5, 5, 2], VoxelState::Free);
        map.inflate_obstacles();
        assert_eq!(map.inflate_at([5, 5, 2]), 0);
    }

    #[test]
    fn zero_inflation_preserves_occupied_cells() {
        let mut map = GridMapBuilder::new(1.0, [10, 10, 10])
            .with_obstacles_inflation(0.0)
            .build()
            .unwrap();
        map.set_state([5, 5, 5], VoxelState::Occupied);
        map.inflate_obstacles();
        assert!(map.is_occupied_inflated(Vector3::new(5.5, 5.5, 5.5)));
        assert!(!map.is_occupied_inflated(Vector3::new(4.5, 5.5, 5.5)));
        map.set_state([5, 5, 5], VoxelState::Free);
        map.inflate_obstacles();
        assert!(!map.is_occupied_inflated(Vector3::new(5.5, 5.5, 5.5)));
    }

    #[test]
    fn inflation_expands_obstacles() {
        let mut m = GridMapBuilder::new(0.5, [10, 10, 10])
            .with_obstacles_inflation(0.6)
            .build()
            .unwrap();
        m.set_state([5, 5, 5], VoxelState::Occupied);
        m.inflate_obstacles(); // step = ceil((0.6-1e-5)/0.5)=2
        assert!(m.is_occupied_inflated(Vector3::new(2.5, 2.5, 2.5)));
        assert!(m.is_occupied_inflated(Vector3::new(3.5, 2.5, 2.5)));
        assert!(!m.is_occupied_inflated(Vector3::new(4.5, 2.5, 2.5)));
        assert!(!m.is_occupied(Vector3::new(3.5, 2.5, 2.5)));
        assert_eq!(m.inflate_at([5, 5, 5]), GRID_MAP_OBS_FLAG + 1);
        assert_eq!(m.inflate_at([6, 5, 5]), 1);
    }

    #[test]
    fn change_inf_buf_counts() {
        let mut m = GridMapBuilder::new(0.5, [10, 10, 10]).build().unwrap();
        m.change_inf_buf(true, [5, 5, 5]);
        assert_eq!(m.inflate_at([5, 5, 5]), GRID_MAP_OBS_FLAG + 1);
        assert_eq!(m.inflate_at([6, 5, 5]), 1);
        assert_eq!(m.inflate_at([7, 5, 5]), 0);
        assert!(m.is_inflated([5, 5, 5]));
        assert!(m.is_inflated([6, 5, 5]));
        assert!(!m.is_inflated([7, 5, 5]));
        m.change_inf_buf(true, [5, 6, 5]);
        assert_eq!(m.inflate_at([5, 5, 5]), GRID_MAP_OBS_FLAG + 2);
        assert_eq!(m.inflate_at([5, 6, 5]), GRID_MAP_OBS_FLAG + 2);
        assert_eq!(m.inflate_at([6, 5, 5]), 2);
        m.change_inf_buf(false, [5, 5, 5]);
        assert_eq!(m.inflate_at([5, 5, 5]), 1);
        assert_eq!(m.inflate_at([5, 6, 5]), GRID_MAP_OBS_FLAG + 1);
        assert_eq!(m.inflate_at([6, 5, 5]), 1);
        m.change_inf_buf(false, [5, 6, 5]);
        assert_eq!(m.inflate_at([5, 5, 5]), 0);
        assert_eq!(m.inflate_at([5, 6, 5]), 0);
        assert!(!m.is_inflated([5, 5, 5]));
    }
    #[test]
    fn inflated_neighborhood_mask_matches_cell_queries() {
        let mut m = GridMapBuilder::new(0.5, [12, 10, 8])
            .with_obstacles_inflation(0.5)
            .with_virtual_wall(-0.1, 2.9)
            .build()
            .unwrap();
        for idx in [[2, 2, 2], [8, 6, 5], [9, 8, 6], [3, 7, 1]] {
            m.set_state(idx, VoxelState::Occupied);
        }
        m.inflate_obstacles();
        for center in [
            Vector3::new(0.5, 0.5, 0.5),
            Vector3::new(3.5, 2.5, 2.5),
            Vector3::new(6.0, 4.0, 3.0),
            Vector3::new(2.5, 3.5, 2.0),
        ] {
            m.move_ring_buffer(center);
            let dims = m.dims();
            for x in 0..dims[0] {
                for y in 0..dims[1] {
                    for z in 0..dims[2] {
                        let mask = m.inflated_neighborhood_mask([x, y, z]);
                        let mut expected = 0u32;
                        for di in -1i32..=1 {
                            let nx = x as i32 + di;
                            if nx < 0 || nx >= dims[0] as i32 {
                                continue;
                            }
                            for dj in -1i32..=1 {
                                let ny = y as i32 + dj;
                                if ny < 0 || ny >= dims[1] as i32 {
                                    continue;
                                }
                                for dk in -1i32..=1 {
                                    let nz = z as i32 + dk;
                                    if nz < 0 || nz >= dims[2] as i32 {
                                        continue;
                                    }
                                    if m.is_inflated([nx as usize, ny as usize, nz as usize]) {
                                        let index = ((di + 1) * 3 + (dj + 1)) as usize * 3
                                            + (dk + 1) as usize;
                                        expected |= 1 << index;
                                    }
                                }
                            }
                        }
                        assert_eq!(mask, expected, "center {x},{y},{z}");
                    }
                }
            }
        }
    }
}
