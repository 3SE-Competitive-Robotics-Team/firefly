//! A* 使用 26 邻域，边代价为 `√(dx²+dy²+dz²)·resolution`。
//! 仅目标节点查询膨胀占据，不检查连线；地图索引绑定占据窗口。
//! 端点在障碍内时沿远离另一端的方向外推到自由节点。

use firefly_error::{Error, ErrorKind};
use firefly_map::GridMap;
use nalgebra::Vector3;

const SQRT_3: f64 = 1.732_050_807_568_877_2;

#[derive(Debug, Clone)]
pub struct AstarConfig {
    pub heuristic_weight: f64,
    pub max_expansions: usize,
}

impl Default for AstarConfig {
    fn default() -> Self {
        Self {
            heuristic_weight: 1.0,
            max_expansions: 500_000,
        }
    }
}

#[derive(Debug, Clone)]
pub struct Path {
    points: Vec<Vector3<f64>>,
}

impl Path {
    #[must_use]
    pub fn points(&self) -> &[Vector3<f64>] {
        &self.points
    }

    #[must_use]
    pub fn into_points(self) -> Vec<Vector3<f64>> {
        self.points
    }
}

/// 线性体素索引（`x * dy * dz + y * dz + z`）。
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord)]
struct Node(u32);

/// 16-byte heap entry: 4 children of our 4-ary heap fit in one exact 64-byte cache line.
#[derive(Clone, Copy)]
struct Entry {
    f: f64,
    node: Node,
    pool_idx: u32,
}

#[derive(Clone, Copy)]
struct HashSlot {
    key: u32,
    round: u32,
    pool_idx: u32,
}

/// Compact 32-byte per-touched-node record; replaces 5 dense full-map arrays (~43 MB).
#[derive(Clone, Copy)]
struct PoolNode {
    g: f64,
    node: Node,
    came_from: u32,
    heap_pos: u32,
    idx: [u32; 3],
}

const NO_PARENT: u32 = u32::MAX;
const CLOSED_NODE: u32 = u32::MAX - 1;
const NO_HEAP: u32 = u32::MAX;
const HEAP_ARITY: usize = 4;
const INITIAL_TABLE_LEN: usize = 4096;

/// `(di, dj, dk, step_class)` for all 27 directions `((di+1)*3+(dj+1))*3+(dk+1)`.
const DIRS: [(i32, i32, i32, usize); 27] = {
    let mut table = [(0, 0, 0, 0); 27];
    let mut idx = 0;
    let mut di = -1i32;
    while di <= 1 {
        let mut dj = -1i32;
        while dj <= 1 {
            let mut dk = -1i32;
            while dk <= 1 {
                table[idx] = (di, dj, dk, (di * di + dj * dj + dk * dk) as usize);
                idx += 1;
                dk += 1;
            }
            dj += 1;
        }
        di += 1;
    }
    table
};

/// A* 搜索器：稀疏开放寻址哈希表 + 紧凑节点池，跨搜索按世代复用（官方 `rounds_`）。
pub struct Astar {
    cancelled: Option<std::sync::Arc<dyn Fn() -> bool + Send + Sync>>,
    config: AstarConfig,
    table: Vec<HashSlot>,
    table_shift: u32,
    pool: Vec<PoolNode>,
    round: u32,
    /// 索引四叉堆（去重 + decrease-key）；`pool[pool_idx].heap_pos` 为堆内下标。
    heap: Vec<Entry>,
}

impl Default for Astar {
    fn default() -> Self {
        Self::with_config(AstarConfig::default())
    }
}

impl Astar {
    #[must_use]
    pub fn with_config(config: AstarConfig) -> Self {
        Self {
            cancelled: None,
            config,
            table: Vec::new(),
            table_shift: 0,
            pool: Vec::new(),
            round: 0,
            heap: Vec::new(),
        }
    }

    /// Cooperative cancellation, checked every 64 expansions.
    pub fn set_cancellation(
        &mut self,
        cancelled: Option<std::sync::Arc<dyn Fn() -> bool + Send + Sync>>,
    ) {
        self.cancelled = cancelled;
    }

    /// # Errors
    ///
    /// `OutOfRange`：起点/终点在地图外或无法外推至自由；`NotFound`：无可达路径；
    /// `ResourceExhausted`：用完节点扩展预算；`Interrupted`：搜索被取消。
    #[fastrace::trace]
    #[allow(clippy::too_many_lines)]
    pub fn search(
        &mut self,
        map: &GridMap,
        start: Vector3<f64>,
        goal: Vector3<f64>,
    ) -> firefly_error::Result<Path> {
        if start.iter().chain(goal.iter()).any(|v| !v.is_finite()) {
            return Err(Error::new(
                ErrorKind::InvalidArgument,
                "non-finite search endpoint",
            ));
        }
        let mut start_pt = start;
        let mut goal_pt = goal;
        let mut start_idx = map
            .index_of(start_pt)
            .ok_or_else(|| Error::new(ErrorKind::OutOfRange, "start is outside the map"))?;
        let mut goal_idx = map
            .index_of(goal_pt)
            .ok_or_else(|| Error::new(ErrorKind::OutOfRange, "goal is outside the map"))?;
        while map.is_occupied_inflated(center_of(map, start_idx)) {
            let dir = (start_pt - goal_pt)
                .try_normalize(0.0)
                .ok_or_else(|| Error::new(ErrorKind::OutOfRange, "start coincides with goal"))?;
            start_pt += dir * map.resolution();
            start_idx = map.index_of(start_pt).ok_or_else(|| {
                Error::new(ErrorKind::OutOfRange, "start extrapolation left the map")
            })?;
        }
        while map.is_occupied_inflated(center_of(map, goal_idx)) {
            let dir = (goal_pt - start_pt)
                .try_normalize(0.0)
                .ok_or_else(|| Error::new(ErrorKind::OutOfRange, "goal coincides with start"))?;
            goal_pt += dir * map.resolution();
            goal_idx = map.index_of(goal_pt).ok_or_else(|| {
                Error::new(ErrorKind::OutOfRange, "goal extrapolation left the map")
            })?;
        }

        if self.table.is_empty() {
            self.table = vec![
                HashSlot {
                    key: 0,
                    round: 0,
                    pool_idx: 0,
                };
                INITIAL_TABLE_LEN
            ];
            self.table_shift = 32 - INITIAL_TABLE_LEN.trailing_zeros();
        }
        self.round = self.round.wrapping_add(1);
        if self.round == 0 {
            for slot in &mut self.table {
                slot.round = 0;
            }
            self.round = 1;
        }
        let round = self.round;
        self.pool.clear();
        self.heap.clear();

        let start_node = Node(Self::linear(map, start_idx));
        let goal_node = Node(Self::linear(map, goal_idx));
        let goal_u32 = [goal_idx[0] as u32, goal_idx[1] as u32, goal_idx[2] as u32];
        let start_u32 = [
            start_idx[0] as u32,
            start_idx[1] as u32,
            start_idx[2] as u32,
        ];
        let res = map.resolution();
        let res_tie = self.config.heuristic_weight * (1.0 + 1.0 / 10000.0) * res;
        let steps = [0.0, res, std::f64::consts::SQRT_2 * res, SQRT_3 * res];

        let start_pool = self.insert_node(start_node, start_u32, 0.0, NO_PARENT, round);
        self.heap_push(Entry {
            f: Self::heuristic_scaled(res_tie, start_u32, goal_u32),
            node: start_node,
            pool_idx: start_pool,
        });

        let [dx, dy, dz] = map.dims();
        let stride_x = (dy * dz) as i32;
        let stride_y = dz as i32;
        let mut expansions = 0usize;
        while let Some(Entry { node, pool_idx, .. }) = self.heap_pop() {
            if expansions.is_multiple_of(64)
                && self.cancelled.as_ref().is_some_and(|cancelled| cancelled())
            {
                return Err(Error::new(ErrorKind::Interrupted, "a* cancelled"));
            }
            if node == goal_node {
                return Ok(self.reconstruct(map, pool_idx, start_pt, goal_pt));
            }
            if expansions >= self.config.max_expansions {
                return Err(Error::new(
                    ErrorKind::ResourceExhausted,
                    "a* exceeded expansion limit",
                ));
            }
            expansions += 1;
            let rec = &mut self.pool[pool_idx as usize];
            let g = rec.g;
            let cur_idx = rec.idx;
            rec.heap_pos = CLOSED_NODE;
            let idx = [
                cur_idx[0] as usize,
                cur_idx[1] as usize,
                cur_idx[2] as usize,
            ];
            let mut free_mask = Self::free_neighbor_mask(map, idx, [dx, dy, dz]);
            let base_lin = node.0 as i32;
            while free_mask != 0 {
                let dir = free_mask.trailing_zeros() as usize;
                free_mask &= free_mask - 1;
                let (di, dj, dk, step_class) = DIRS[dir];
                let nb = Node((base_lin + di * stride_x + dj * stride_y + dk) as u32);
                let nb_idx = [
                    (cur_idx[0] as i32 + di) as u32,
                    (cur_idx[1] as i32 + dj) as u32,
                    (cur_idx[2] as i32 + dk) as u32,
                ];
                self.relax_neighbor(
                    res_tie,
                    goal_u32,
                    pool_idx,
                    g,
                    nb,
                    steps[step_class],
                    nb_idx,
                    round,
                );
            }
        }
        Err(Error::new(ErrorKind::NotFound, "no path found"))
    }

    #[inline]
    fn free_neighbor_mask(map: &GridMap, idx: [usize; 3], [dx, dy, dz]: [usize; 3]) -> u32 {
        let blocked = map.inflated_neighborhood_mask(idx);
        let mut free_mask = (!blocked) & 0x07FF_DFFF;
        if idx[0] == 0 {
            free_mask &= !0x0000_01FF;
        }
        if idx[0] + 1 == dx {
            free_mask &= !0x07FC_0000;
        }
        if idx[1] == 0 {
            free_mask &= !0x001C_0E07;
        }
        if idx[1] + 1 == dy {
            free_mask &= !0x0703_81C0;
        }
        if idx[2] == 0 {
            free_mask &= !0x0124_9249;
        }
        if idx[2] + 1 == dz {
            free_mask &= !0x0492_4924;
        }
        free_mask
    }

    #[inline]
    fn hash(key: u32, shift: u32) -> usize {
        (key.wrapping_mul(0x9E37_79B9) >> shift) as usize
    }

    #[inline]
    fn lookup_node(&self, key: u32, round: u32) -> Option<u32> {
        let mask = self.table.len() - 1;
        let mut slot = Self::hash(key, self.table_shift);
        loop {
            let entry = self.table[slot];
            if entry.round != round {
                return None;
            }
            if entry.key == key {
                return Some(entry.pool_idx);
            }
            slot = (slot + 1) & mask;
        }
    }

    #[inline]
    fn insert_node(
        &mut self,
        node: Node,
        idx: [u32; 3],
        g: f64,
        came_from: u32,
        round: u32,
    ) -> u32 {
        if (self.pool.len() + 1) * 2 >= self.table.len() {
            self.grow_table(round);
        }
        let pool_idx = self.pool.len() as u32;
        self.pool.push(PoolNode {
            g,
            node,
            came_from,
            heap_pos: NO_HEAP,
            idx,
        });
        let mask = self.table.len() - 1;
        let mut slot = Self::hash(node.0, self.table_shift);
        while self.table[slot].round == round {
            slot = (slot + 1) & mask;
        }
        self.table[slot] = HashSlot {
            key: node.0,
            round,
            pool_idx,
        };
        pool_idx
    }

    #[cold]
    fn grow_table(&mut self, round: u32) {
        let new_len = self.table.len() * 2;
        let new_shift = 32 - new_len.trailing_zeros();
        let mask = new_len - 1;
        let mut new_table = vec![
            HashSlot {
                key: 0,
                round: 0,
                pool_idx: 0,
            };
            new_len
        ];
        for (pool_idx, rec) in self.pool.iter().enumerate() {
            let mut slot = Self::hash(rec.node.0, new_shift);
            while new_table[slot].round == round {
                slot = (slot + 1) & mask;
            }
            new_table[slot] = HashSlot {
                key: rec.node.0,
                round,
                pool_idx: pool_idx as u32,
            };
        }
        self.table = new_table;
        self.table_shift = new_shift;
    }

    #[inline]
    #[allow(
        clippy::too_many_arguments,
        reason = "展开热路径，避免为邻居临时打包结构体"
    )]
    fn relax_neighbor(
        &mut self,
        res_tie: f64,
        goal_idx: [u32; 3],
        parent_pool: u32,
        g: f64,
        nb: Node,
        step_len: f64,
        nb_idx: [u32; 3],
        round: u32,
    ) {
        let tentative = g + step_len;
        let pool_idx = if let Some(existing) = self.lookup_node(nb.0, round) {
            let rec = &mut self.pool[existing as usize];
            if rec.heap_pos == CLOSED_NODE || tentative >= rec.g {
                return;
            }
            rec.g = tentative;
            rec.came_from = parent_pool;
            existing
        } else {
            self.insert_node(nb, nb_idx, tentative, parent_pool, round)
        };
        self.heap_push(Entry {
            f: tentative + Self::heuristic_scaled(res_tie, nb_idx, goal_idx),
            node: nb,
            pool_idx,
        });
    }

    #[cfg(test)]
    fn fill_neighbors(map: &GridMap, idx: [usize; 3], out: &mut Vec<(Node, f64, [usize; 3])>) {
        out.clear();
        let res = map.resolution();
        let steps = [0.0, res, std::f64::consts::SQRT_2 * res, SQRT_3 * res];
        let mut free_mask = Self::free_neighbor_mask(map, idx, map.dims());
        while free_mask != 0 {
            let dir = free_mask.trailing_zeros() as usize;
            free_mask &= free_mask - 1;
            let (di, dj, dk, step_class) = DIRS[dir];
            let nidx = [
                (idx[0] as i32 + di) as usize,
                (idx[1] as i32 + dj) as usize,
                (idx[2] as i32 + dk) as usize,
            ];
            out.push((Node(Self::linear(map, nidx)), steps[step_class], nidx));
        }
    }

    /// f 相同时取 node 较大者先出。
    #[inline]
    fn heap_less(a: &Entry, b: &Entry) -> bool {
        match a.f.total_cmp(&b.f) {
            std::cmp::Ordering::Less => true,
            std::cmp::Ordering::Greater => false,
            std::cmp::Ordering::Equal => a.node > b.node,
        }
    }

    #[inline]
    fn heap_push(&mut self, entry: Entry) {
        let pos = self.pool[entry.pool_idx as usize].heap_pos;
        if pos == NO_HEAP {
            let index = self.heap.len();
            self.pool[entry.pool_idx as usize].heap_pos = index as u32;
            self.heap.push(entry);
            self.sift_up(index);
        } else {
            let index = pos as usize;
            self.heap[index] = entry;
            self.sift_up(index);
        }
    }

    #[inline]
    fn heap_pop(&mut self) -> Option<Entry> {
        let last = self.heap.pop()?;
        if self.heap.is_empty() {
            self.pool[last.pool_idx as usize].heap_pos = NO_HEAP;
            return Some(last);
        }
        let root = std::mem::replace(&mut self.heap[0], last);
        self.pool[root.pool_idx as usize].heap_pos = NO_HEAP;
        self.pool[self.heap[0].pool_idx as usize].heap_pos = 0;
        self.sift_down(0);
        Some(root)
    }

    #[inline]
    fn sift_up(&mut self, mut index: usize) {
        while index > 0 {
            let parent = (index - 1) / HEAP_ARITY;
            if !Self::heap_less(&self.heap[index], &self.heap[parent]) {
                break;
            }
            self.heap.swap(index, parent);
            self.pool[self.heap[index].pool_idx as usize].heap_pos = index as u32;
            self.pool[self.heap[parent].pool_idx as usize].heap_pos = parent as u32;
            index = parent;
        }
    }

    #[inline]
    fn sift_down(&mut self, mut index: usize) {
        loop {
            let first = HEAP_ARITY * index + 1;
            if first >= self.heap.len() {
                break;
            }
            let end = (first + HEAP_ARITY).min(self.heap.len());
            let mut smallest = first;
            for child in first + 1..end {
                if Self::heap_less(&self.heap[child], &self.heap[smallest]) {
                    smallest = child;
                }
            }
            if !Self::heap_less(&self.heap[smallest], &self.heap[index]) {
                break;
            }
            self.heap.swap(index, smallest);
            self.pool[self.heap[index].pool_idx as usize].heap_pos = index as u32;
            self.pool[self.heap[smallest].pool_idx as usize].heap_pos = smallest as u32;
            index = smallest;
        }
    }

    #[inline]
    fn heuristic_scaled(res_tie: f64, a: [u32; 3], b: [u32; 3]) -> f64 {
        let dx = a[0].abs_diff(b[0]);
        let dy = a[1].abs_diff(b[1]);
        let dz = a[2].abs_diff(b[2]);
        let low = dx.min(dy).min(dz);
        let high = dx.max(dy).max(dz);
        let mid = dx + dy + dz - low - high;
        res_tie
            * (SQRT_3 * f64::from(low)
                + std::f64::consts::SQRT_2 * f64::from(mid - low)
                + f64::from(high - mid))
    }

    /// 对角启发（对照官方 `tie_breaker_ * getDiagHeu`）。
    #[cfg(test)]
    fn heuristic(map: &GridMap, a: [usize; 3], b: [usize; 3]) -> f64 {
        const TIE_BREAKER: f64 = 1.0 + 1.0 / 10000.0;
        Self::heuristic_scaled(
            TIE_BREAKER * map.resolution(),
            [a[0] as u32, a[1] as u32, a[2] as u32],
            [b[0] as u32, b[1] as u32, b[2] as u32],
        )
    }

    #[inline]
    fn linear(map: &GridMap, idx: [usize; 3]) -> u32 {
        let [_, dy, dz] = map.dims();
        ((idx[0] * dy + idx[1]) * dz + idx[2]) as u32
    }

    fn reconstruct(
        &self,
        map: &GridMap,
        goal_pool: u32,
        start: Vector3<f64>,
        goal_point: Vector3<f64>,
    ) -> Path {
        let mut chain = vec![goal_pool];
        let mut current = goal_pool;
        while current != NO_PARENT {
            let prev = self.pool[current as usize].came_from;
            if prev == NO_PARENT {
                break;
            }
            chain.push(prev);
            current = prev;
        }
        chain.reverse();
        let r = map.resolution();
        let origin = map.origin();
        let mut points: Vec<Vector3<f64>> = Vec::with_capacity(chain.len() + 2);
        for pool_idx in chain {
            let idx = self.pool[pool_idx as usize].idx;
            points.push(Vector3::new(
                origin.x + (f64::from(idx[0]) + 0.5) * r,
                origin.y + (f64::from(idx[1]) + 0.5) * r,
                origin.z + (f64::from(idx[2]) + 0.5) * r,
            ));
        }
        // 保留中心连边；精确端点到所在体素中心的线段完全位于该体素内。
        if points.first() != Some(&start) {
            points.insert(0, start);
        }
        if points.last() != Some(&goal_point) {
            points.push(goal_point);
        }
        Path { points }
    }
}

/// 索引 → 体素中心（`world = origin + (idx + 0.5) * resolution`）。
fn center_of(map: &GridMap, idx: [usize; 3]) -> Vector3<f64> {
    let o = map.origin();
    let r = map.resolution();
    Vector3::new(
        o.x + (idx[0] as f64 + 0.5) * r,
        o.y + (idx[1] as f64 + 0.5) * r,
        o.z + (idx[2] as f64 + 0.5) * r,
    )
}

#[cfg(test)]
mod tests {
    use super::*;

    fn empty_map() -> GridMap {
        firefly_map::GridMapBuilder::new(1.0, [10, 10, 10])
            .with_obstacles_inflation(1.0)
            .build()
            .unwrap()
    }

    fn search(
        astar: &mut Astar,
        map: &GridMap,
        start: [f64; 3],
        goal: [f64; 3],
    ) -> firefly_error::Result<Path> {
        astar.search(
            map,
            Vector3::new(start[0], start[1], start[2]),
            Vector3::new(goal[0], goal[1], goal[2]),
        )
    }

    #[test]
    fn straight_line_path() {
        let map = empty_map();
        let mut astar = Astar::default();
        let path = search(&mut astar, &map, [0.5, 0.5, 0.5], [9.5, 0.5, 0.5]).unwrap();
        assert_eq!(path.points().first(), Some(&Vector3::new(0.5, 0.5, 0.5)));
        assert_eq!(path.points().last(), Some(&Vector3::new(9.5, 0.5, 0.5)));
        assert!(path.points().len() <= 10);
    }

    #[test]
    fn expansion_budget_and_cancellation_have_distinct_kinds() {
        let map = empty_map();
        let mut astar = Astar::with_config(AstarConfig {
            max_expansions: 0,
            ..AstarConfig::default()
        });
        let run = |astar: &mut Astar| search(astar, &map, [0.5; 3], [9.5; 3]).unwrap_err();
        assert_eq!(run(&mut astar).kind(), ErrorKind::ResourceExhausted);
        astar.set_cancellation(Some(std::sync::Arc::new(|| true)));
        assert_eq!(run(&mut astar).kind(), ErrorKind::Interrupted);
    }

    #[test]
    fn no_path_when_blocked() {
        let mut map = empty_map();
        for y in 0..10 {
            for z in 0..10 {
                map.set_state([5, y, z], firefly_map::VoxelState::Occupied);
            }
        }
        map.inflate_obstacles();
        let mut astar = Astar::default();
        let r = search(&mut astar, &map, [0.5, 0.5, 0.5], [9.5, 9.5, 0.5]);
        assert_eq!(r.unwrap_err().kind(), ErrorKind::NotFound);
    }

    #[test]
    fn detours_around_wall_in_3d() {
        let mut map = empty_map();
        for y in 2..8 {
            for z in 0..2 {
                map.set_state([4, y, z], firefly_map::VoxelState::Occupied);
            }
        }
        map.inflate_obstacles();
        let mut astar = Astar::default();
        let path = search(&mut astar, &map, [0.5, 4.5, 0.5], [9.5, 4.5, 0.5]).unwrap();
        assert!(
            path.points()
                .iter()
                .all(|p| !(p.x > 3.5 && p.x < 4.5 && (2.0..=8.0).contains(&p.y) && p.z < 2.0))
        );
        assert!(path.points().len() > 2);
    }

    #[test]
    fn diagonal_step_checks_only_destination_occupancy() {
        for dims in [[2, 2, 1], [2, 2, 2]] {
            let mut map = firefly_map::GridMapBuilder::new(1.0, dims)
                .with_obstacles_inflation(0.)
                .build()
                .unwrap();
            let last = [1, 1, dims[2] - 1];
            for x in 0..2 {
                for y in 0..2 {
                    for z in 0..dims[2] {
                        let idx = [x, y, z];
                        if idx != [0, 0, 0] && idx != last {
                            map.set_state(idx, firefly_map::VoxelState::Occupied);
                        }
                    }
                }
            }
            map.inflate_obstacles();
            let start = [0.5, 0.5, 0.5];
            let goal = [1.5, 1.5, last[2] as f64 + 0.5];
            let path = search(&mut Astar::default(), &map, start, goal).unwrap();
            assert_eq!(path.points(), &[Vector3::from(start), Vector3::from(goal)]);
        }
    }

    #[test]
    fn open_grid_path_length_is_analytic_optimum() {
        let map = empty_map();
        let mut astar = Astar::default();
        let path = search(&mut astar, &map, [0.5, 0.5, 0.5], [8.5, 8.5, 8.5]).unwrap();
        let len: f64 = path.points().windows(2).map(|w| (w[1] - w[0]).norm()).sum();
        assert!(
            (len - 8.0 * 3f64.sqrt()).abs() < 1e-6,
            "开放网格应对角最优，实际 {len:.6}"
        );
    }

    #[test]
    fn off_map_endpoints_error_without_search() {
        let map = empty_map();
        let mut astar = Astar::default();
        assert_eq!(
            search(&mut astar, &map, [-5.0, 0.5, 0.5], [9.5, 9.5, 9.5])
                .unwrap_err()
                .kind(),
            ErrorKind::OutOfRange
        );
        assert_eq!(
            search(&mut astar, &map, [0.5, 0.5, 0.5], [50.0, 50.0, 50.0])
                .unwrap_err()
                .kind(),
            ErrorKind::OutOfRange
        );
    }

    #[test]
    fn path_nodes_keep_inflated_clearance() {
        let mut map = empty_map();
        map.set_state([5, 5, 5], firefly_map::VoxelState::Occupied);
        map.inflate_obstacles();
        let mut astar = Astar::default();
        let path = search(&mut astar, &map, [1.5, 1.5, 1.5], [9.5, 9.5, 9.5]).unwrap();
        for p in path.points() {
            assert!(!map.is_occupied_inflated(*p), "路径点 {p:?} 落在膨胀层内");
        }
        let idx: Vec<_> = path
            .points()
            .iter()
            .map(|p| map.index_of(*p).expect("路径点应在地图内"))
            .collect();
        for w in idx.windows(2) {
            for axis in 0..3 {
                assert!(
                    w[0][axis].abs_diff(w[1][axis]) <= 1,
                    "相邻路径格轴差 >1: {:?} -> {:?}",
                    w[0],
                    w[1]
                );
            }
        }
        assert_eq!(path.points().first(), Some(&Vector3::new(1.5, 1.5, 1.5)));
        assert_eq!(path.points().last(), Some(&Vector3::new(9.5, 9.5, 9.5)));
    }

    #[test]
    fn buffer_reused_across_searches() {
        let map = empty_map();
        let mut astar = Astar::default();
        let p1 = search(&mut astar, &map, [0.5, 0.5, 0.5], [9.5, 9.5, 0.5]).unwrap();
        assert!(p1.points().len() > 2);
        assert_eq!(astar.round, 1);
        let p2 = search(&mut astar, &map, [0.5, 0.5, 0.5], [9.5, 9.5, 9.5]).unwrap();
        assert!(p2.points().len() > 2);
        assert_eq!(astar.round, 2);
    }

    #[test]
    fn corner_touch_allows_diagonal_step_like_upstream() {
        let mut map = firefly_map::GridMapBuilder::new(1., [10, 10, 10])
            .with_obstacles_inflation(0.)
            .build()
            .unwrap();
        map.set_state([5, 5, 5], firefly_map::VoxelState::Occupied);
        map.inflate_obstacles();
        let path = search(
            &mut Astar::default(),
            &map,
            [4.5, 5.5, 5.5],
            [5.5, 4.5, 5.5],
        )
        .unwrap();
        let length: f64 = path.points().windows(2).map(|w| (w[1] - w[0]).norm()).sum();
        assert!((length - std::f64::consts::SQRT_2).abs() < 1e-12);
        assert_eq!(path.points().len(), 2);
    }

    #[test]
    fn distinct_endpoints_in_one_voxel_are_preserved() {
        let path = search(
            &mut Astar::default(),
            &empty_map(),
            [0.1, 0.2, 0.3],
            [0.7, 0.8, 0.9],
        )
        .unwrap();
        assert_eq!(path.points().first(), Some(&Vector3::new(0.1, 0.2, 0.3)));
        assert_eq!(path.points().last(), Some(&Vector3::new(0.7, 0.8, 0.9)));
    }

    #[test]
    fn fine_grid_large_map() {
        let mut map = firefly_map::GridMapBuilder::new(0.1, [280, 80, 32])
            .build()
            .unwrap();
        for x in 100..180 {
            for z in 0..32 {
                for y in 0..40 {
                    map.set_state([x, y, z], firefly_map::VoxelState::Occupied);
                }
            }
        }
        let mut astar = Astar::default();
        let path = search(&mut astar, &map, [1.0, 4.0, 1.0], [27.0, 4.0, 1.0]).unwrap();
        assert!(path.points().len() > 100);
    }

    #[test]
    fn heuristic_matches_official_diag_heu() {
        let map = empty_map();
        let tb = 1.0 + 1.0 / 10000.0;
        for (b, cells) in [
            ([5usize, 0, 0], 5.0),                // 轴向
            ([0, 0, 1], 1.0),                     // 单步
            ([1, 1, 1], 3f64.sqrt()),             // 体对角
            ([3, 2, 0], 2.0 * 2f64.sqrt() + 1.0), // 面对角 + 轴向
        ] {
            let h = Astar::heuristic(&map, [0, 0, 0], b);
            assert!((h - tb * cells).abs() < 1e-12, "b={b:?} h={h}");
        }
        let fine = firefly_map::GridMapBuilder::new(0.5, [10, 10, 10])
            .build()
            .unwrap();
        let h = Astar::heuristic(&fine, [0, 0, 0], [4, 0, 0]);
        assert!((h - tb * 2.0).abs() < 1e-12);
    }

    #[test]
    fn start_inside_occupied_is_pushed_out_to_free() {
        let mut map = empty_map();
        map.set_state([2, 5, 5], firefly_map::VoxelState::Occupied);
        map.inflate_obstacles();
        let mut astar = Astar::default();
        let path = search(&mut astar, &map, [2.5, 5.5, 5.5], [9.5, 5.5, 5.5]).unwrap();
        assert_eq!(path.points().first(), Some(&Vector3::new(0.5, 5.5, 5.5)));
        assert_eq!(path.points().last(), Some(&Vector3::new(9.5, 5.5, 5.5)));
    }

    #[test]
    fn start_inside_inflation_is_pushed_out() {
        let mut map = empty_map();
        map.set_state([3, 5, 5], firefly_map::VoxelState::Occupied);
        map.inflate_obstacles(); // 起点 [2,5,5] 落在膨胀层内，原始自由
        let mut astar = Astar::default();
        let path = search(&mut astar, &map, [2.5, 5.5, 5.5], [9.5, 5.5, 5.5]).unwrap();
        assert_eq!(path.points().first(), Some(&Vector3::new(1.5, 5.5, 5.5)));
        assert_eq!(path.points().last(), Some(&Vector3::new(9.5, 5.5, 5.5)));
    }

    #[test]
    fn goal_inside_occupied_is_pushed_out_to_free() {
        let mut map = empty_map();
        map.set_state([7, 5, 5], firefly_map::VoxelState::Occupied);
        map.inflate_obstacles();
        let mut astar = Astar::default();
        let path = search(&mut astar, &map, [0.5, 5.5, 5.5], [7.5, 5.5, 5.5]).unwrap();
        assert_eq!(path.points().first(), Some(&Vector3::new(0.5, 5.5, 5.5)));
        assert_eq!(path.points().last(), Some(&Vector3::new(9.5, 5.5, 5.5)));
    }

    #[test]
    fn extrapolation_out_of_map_errors() {
        let mut map = empty_map();
        map.set_state([0, 0, 0], firefly_map::VoxelState::Occupied);
        map.inflate_obstacles(); // 角落起点入障，远离目标方向直接指向图外
        let mut astar = Astar::default();
        let err = search(&mut astar, &map, [0.5, 0.5, 0.5], [9.5, 9.5, 9.5]).unwrap_err();
        assert_eq!(err.kind(), ErrorKind::OutOfRange);
    }
}

#[cfg(test)]
mod gap_tests {
    use super::*;
    use firefly_map::{GridMapBuilder, VoxelState};

    #[test]
    fn finds_path_through_gap() {
        let mut map = GridMapBuilder::new(1.0, [12, 12, 12])
            .with_obstacles_inflation(0.0)
            .build()
            .unwrap();
        for x in [5usize, 7] {
            for y in 0..12 {
                for z in 0..12 {
                    if y == 6 {
                        continue; // 门
                    }
                    map.set_state([x, y, z], VoxelState::Occupied);
                }
            }
        }
        map.inflate_obstacles();
        let mut astar = Astar::default();
        let path = astar
            .search(
                &map,
                Vector3::new(0.5, 6.5, 0.5),
                Vector3::new(11.5, 6.5, 0.5),
            )
            .expect("应找到穿门路径");
        let through_gap = path
            .points()
            .iter()
            .any(|p| p.x >= 4.5 && p.x <= 7.5 && (p.y - 6.5).abs() < 1.0);
        assert!(through_gap, "A* 应穿过门缝而非绕外圈");
    }
}

#[cfg(test)]
mod neighbor_tests {
    use super::*;
    use firefly_map::{GridMapBuilder, VirtualWall, VoxelState};

    fn upstream_neighbors(map: &GridMap, idx: [usize; 3]) -> Vec<(u32, f64)> {
        let [dx, dy, dz] = map.dims();
        let [x, y, z] = idx;
        let mut out = Vec::with_capacity(26);
        for i in -1i32..=1 {
            for j in -1i32..=1 {
                for k in -1i32..=1 {
                    if i == 0 && j == 0 && k == 0 {
                        continue;
                    }
                    let (nx, ny, nz) = (x as i32 + i, y as i32 + j, z as i32 + k);
                    if nx < 0
                        || ny < 0
                        || nz < 0
                        || nx >= dx as i32
                        || ny >= dy as i32
                        || nz >= dz as i32
                    {
                        continue;
                    }
                    let nidx = [nx as usize, ny as usize, nz as usize];
                    if map.is_occupied_inflated(center_of(map, nidx)) {
                        continue;
                    }
                    out.push((
                        Astar::linear(map, nidx),
                        f64::from(i * i + j * j + k * k).sqrt() * map.resolution(),
                    ));
                }
            }
        }
        out
    }

    #[test]
    fn fill_neighbors_matches_upstream_occupancy() {
        let mut map = GridMapBuilder::new(0.4, [12, 12, 12])
            .with_origin(Vector3::new(-1.3, 2.1, -0.7))
            .with_obstacles_inflation(0.8)
            .build()
            .unwrap();
        let mut seed = 0x2E8B_A5F3_4C1D_77E9_u64;
        let mut draw = || {
            seed = seed
                .wrapping_mul(6_364_136_223_846_793_005)
                .wrapping_add(1_442_695_040_888_963_407);
            (seed >> 33) as usize % 12
        };
        for _ in 0..40 {
            map.set_state([draw(), draw(), draw()], VoxelState::Occupied);
        }
        map.inflate_obstacles();
        map.set_virtual_wall(VirtualWall {
            ground: 0.0,
            ceil: 3.0,
        });
        let mut actual = Vec::new();
        for x in 0..12 {
            for y in 0..12 {
                for z in 0..12 {
                    let idx = [x, y, z];
                    Astar::fill_neighbors(&map, idx, &mut actual);
                    let got: Vec<(u32, f64)> = actual
                        .iter()
                        .map(|&(node, step, _)| (node.0, step))
                        .collect();
                    assert_eq!(got, upstream_neighbors(&map, idx), "at {idx:?}");
                }
            }
        }
    }
}
