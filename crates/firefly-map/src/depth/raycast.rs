//! `raycast.cpp`: integer-cell direction, strict tie comparisons, end cell excluded.
use crate::observed::EVIDENCE_PAGE_WORDS;
#[cfg(test)]
use nalgebra::Vector3;

#[derive(Clone, Copy)]
struct TableSlot {
    addr: u32,
    slot: u32,
}

const EMPTY_ADDR: u32 = u32::MAX;
const L1_CACHE_LEN: usize = 512;

/// Fully traversed cells need one free update. Only endpoints can receive both
/// occupied and free votes, so only they need exact counts.
pub(super) struct FrameRays {
    /// Cache-resident open-addressed map `addr -> endpoint slot`.
    endpoint_table: Vec<TableSlot>,
    endpoint_table_shift: u32,
    touched_table: Vec<u32>,
    /// 4 KB L1 direct-mapped cache `(addr, slot)` covering >3 depth rows of
    /// duplicate pixels without touching bitmasks or hash table.
    l1_cache: [(u32, u32); L1_CACHE_LEN],
    /// Separate per-`4×4×4`-sub-brick bitmasks so every `8×8×8` brick (8 `u64`s = 64 B)
    /// fits in one single cache line.
    pub(super) visited: Vec<u64>,
    endpoint: Vec<u64>,
    prob: Vec<u64>,
    /// 1 bit per `8×8×8` (512-voxel) brick (~864 B total, L1-resident).
    visited_page_mask: Vec<u64>,
    endpoint_brick_mask: Vec<u64>,
    prob_brick_mask: Vec<u64>,
    touched_visited_bricks: Vec<u32>,
    touched_endpoint_bricks: Vec<u32>,
    /// Hot vote counters `(hits, misses)` (8 B/endpoint, L2-resident).
    endpoint_votes: Vec<(u32, u32)>,
    /// Cold ray-start geometry written once on insertion and read once sequentially in DDA.
    endpoints: Vec<EndpointGeom>,
    inv_lut: Vec<f64>,
    misses_saturate_at_free: bool,
    pub(super) updates: Vec<(usize, u32)>,
    pub(super) cell_count: usize,
    last_endpoint_addr: usize,
    last_endpoint_slot: u32,
}

struct EndpointGeom {
    start: [f64; 3],
    cell: [i32; 3],
    local: [i32; 3],
    address: u32,
}

impl FrameRays {
    pub(super) fn new(capacity: usize, max_dim: usize, misses_saturate_at_free: bool) -> Self {
        let words = capacity.div_ceil(64).next_multiple_of(EVIDENCE_PAGE_WORDS);
        let num_bricks = words / EVIDENCE_PAGE_WORDS;
        let brick_words = num_bricks.div_ceil(64);
        let mut prob = vec![0_u64; words];
        let mut prob_brick_mask = vec![0_u64; brick_words];
        if !misses_saturate_at_free {
            let active_words = capacity.div_ceil(64);
            for w in &mut prob[..active_words] {
                *w = u64::MAX;
            }
            if !capacity.is_multiple_of(64) {
                prob[active_words - 1] = (1 << (capacity % 64)) - 1;
            }
            prob_brick_mask.fill(u64::MAX);
            if !num_bricks.is_multiple_of(64) {
                prob_brick_mask[brick_words - 1] = (1_u64 << (num_bricks % 64)) - 1;
            }
        }
        let mut inv_lut = Vec::with_capacity(max_dim + 2);
        inv_lut.push(f64::INFINITY);
        for d in 1..=max_dim + 1 {
            inv_lut.push(1.0 / (d as f64));
        }
        let table_len = (capacity.saturating_mul(2).next_power_of_two()).clamp(64, 16_384);
        let shift = 32 - table_len.trailing_zeros();
        Self {
            endpoint_table: vec![
                TableSlot {
                    addr: EMPTY_ADDR,
                    slot: 0
                };
                table_len
            ],
            endpoint_table_shift: shift,
            touched_table: Vec::new(),
            l1_cache: [(EMPTY_ADDR, 0); L1_CACHE_LEN],
            visited: vec![0; words],
            endpoint: vec![0; words],
            prob,
            visited_page_mask: vec![0; brick_words],
            endpoint_brick_mask: vec![0; brick_words],
            prob_brick_mask,
            touched_visited_bricks: Vec::new(),
            touched_endpoint_bricks: Vec::new(),
            endpoint_votes: Vec::new(),
            endpoints: Vec::new(),
            inv_lut,
            misses_saturate_at_free,
            updates: Vec::new(),
            cell_count: 0,
            last_endpoint_addr: usize::MAX,
            last_endpoint_slot: 0,
        }
    }

    pub(super) fn clear(&mut self) {
        for &brick in &self.touched_visited_bricks {
            let b = brick as usize;
            let base = b * EVIDENCE_PAGE_WORDS;
            self.visited[base..base + EVIDENCE_PAGE_WORDS].fill(0);
            self.visited_page_mask[b >> 6] = 0;
        }
        for &brick in &self.touched_endpoint_bricks {
            let b = brick as usize;
            let base = b * EVIDENCE_PAGE_WORDS;
            self.endpoint[base..base + EVIDENCE_PAGE_WORDS].fill(0);
            self.endpoint_brick_mask[b >> 6] = 0;
        }
        for &t in &self.touched_table {
            self.endpoint_table[t as usize].addr = EMPTY_ADDR;
        }
        self.touched_visited_bricks.clear();
        self.touched_endpoint_bricks.clear();
        self.touched_table.clear();
        self.l1_cache.fill((EMPTY_ADDR, 0));
        self.endpoint_votes.clear();
        self.endpoints.clear();
        self.updates.clear();
        self.cell_count = 0;
        self.last_endpoint_addr = usize::MAX;
        self.last_endpoint_slot = 0;
    }

    #[inline]
    fn table_hash(addr: u32, shift: u32) -> usize {
        (addr.wrapping_mul(0x9E37_79B9) >> shift) as usize
    }

    #[inline]
    fn table_get(&self, address: usize) -> u32 {
        let key = address as u32;
        let mask = self.endpoint_table.len() - 1;
        let mut idx = Self::table_hash(key, self.endpoint_table_shift);
        loop {
            let entry = self.endpoint_table[idx];
            if entry.addr == key {
                return entry.slot;
            }
            debug_assert!(entry.addr != EMPTY_ADDR);
            idx = (idx + 1) & mask;
        }
    }

    fn table_insert(&mut self, address: usize, slot: u32) {
        if self.endpoints.len() * 2 >= self.endpoint_table.len() {
            self.grow_table();
        }
        let key = address as u32;
        let mask = self.endpoint_table.len() - 1;
        let mut idx = Self::table_hash(key, self.endpoint_table_shift);
        while self.endpoint_table[idx].addr != EMPTY_ADDR {
            idx = (idx + 1) & mask;
        }
        self.endpoint_table[idx] = TableSlot { addr: key, slot };
        self.touched_table.push(idx as u32);
    }

    fn grow_table(&mut self) {
        let new_len = self.endpoint_table.len() * 2;
        let new_shift = 32 - new_len.trailing_zeros();
        let mask = new_len - 1;
        let mut new_table = vec![
            TableSlot {
                addr: EMPTY_ADDR,
                slot: 0
            };
            new_len
        ];
        self.touched_table.clear();
        for (slot_idx, ep) in self.endpoints.iter().enumerate() {
            let key = ep.address;
            let mut idx = Self::table_hash(key, new_shift);
            while new_table[idx].addr != EMPTY_ADDR {
                idx = (idx + 1) & mask;
            }
            new_table[idx] = TableSlot {
                addr: key,
                slot: slot_idx as u32,
            };
            self.touched_table.push(idx as u32);
        }
        self.endpoint_table = new_table;
        self.endpoint_table_shift = new_shift;
    }

    #[inline]
    pub(super) fn misses_saturate_at_free(&self) -> bool {
        self.misses_saturate_at_free
    }

    #[inline]
    pub(super) fn require_update(&mut self, address: usize) {
        let word_idx = address >> 6;
        let bit = 1_u64 << (address & 63);
        if self.prob[word_idx] & bit == 0 {
            self.prob[word_idx] |= bit;
            let brick = word_idx >> 3;
            self.prob_brick_mask[brick >> 6] |= 1_u64 << (brick & 63);
        }
    }

    #[inline]
    pub(super) fn probability_word(&self, word: usize) -> u64 {
        self.prob[word]
    }

    #[inline]
    pub(super) fn set_probability_word(&mut self, word: usize, value: u64) {
        self.prob[word] = value;
    }

    #[inline]
    pub(super) fn prob_brick_mask_len(&self) -> usize {
        self.prob_brick_mask.len()
    }

    #[inline]
    pub(super) fn prob_brick_mask_word(&self, bw: usize) -> u64 {
        self.prob_brick_mask[bw]
    }

    #[inline]
    pub(super) fn prob_brick_is_non_zero(&self, brick_id: usize) -> bool {
        self.prob_brick_mask[brick_id >> 6] & (1_u64 << (brick_id & 63)) != 0
    }

    #[inline]
    pub(super) fn clear_prob_brick_flag(&mut self, brick_id: usize) {
        if self.misses_saturate_at_free {
            self.prob_brick_mask[brick_id >> 6] &= !(1_u64 << (brick_id & 63));
        }
    }

    #[inline]
    pub(super) fn saturated_free(&mut self, address: usize) {
        if self.misses_saturate_at_free {
            self.prob[address >> 6] &= !(1_u64 << (address & 63));
        }
    }

    #[inline]
    pub(super) fn visited_page_mask(&self) -> &[u64] {
        &self.visited_page_mask
    }

    #[inline]
    pub(super) fn clear_visited(&mut self, address: usize) {
        self.visited[address >> 6] &= !(1_u64 << (address & 63));
    }

    #[inline]
    pub(super) fn mark_visited(&mut self, address: usize) {
        let word_idx = address >> 6;
        let cell_bit = 1_u64 << (address & 63);
        let brick = word_idx >> 3;
        let bword = &mut self.visited_page_mask[brick >> 6];
        let brick_bit = 1_u64 << (brick & 63);
        if *bword & brick_bit == 0 {
            *bword |= brick_bit;
            self.touched_visited_bricks.push(brick as u32);
        }
        self.visited[word_idx] |= cell_bit;
    }

    #[inline]
    fn first_visit(&mut self, address: usize, ep_slot: u32) -> bool {
        let word_idx = address >> 6;
        let cell_bit = 1_u64 << (address & 63);
        if self.visited[word_idx] & cell_bit != 0 {
            return false;
        }
        let brick = word_idx >> 3;
        let bword = &mut self.visited_page_mask[brick >> 6];
        let brick_bit = 1_u64 << (brick & 63);
        if *bword & brick_bit == 0 {
            *bword |= brick_bit;
            self.touched_visited_bricks.push(brick as u32);
        }
        self.visited[word_idx] |= cell_bit;
        self.cell_count += 1;
        if self.prob[word_idx] & cell_bit != 0 {
            self.updates.push((address, ep_slot));
        }
        true
    }

    #[inline]
    pub(super) fn endpoint_at(
        &mut self,
        address: usize,
        start: [f64; 3],
        cell: [i32; 3],
        local: [i32; 3],
        hit: bool,
    ) {
        if address == self.last_endpoint_addr {
            let votes = &mut self.endpoint_votes[self.last_endpoint_slot as usize];
            if hit {
                let first_hit = votes.0 == 0;
                votes.0 += 1;
                if first_hit {
                    self.require_update(address);
                }
            } else {
                votes.1 += 1;
            }
            return;
        }
        let addr_u32 = address as u32;
        let cidx = ((addr_u32 ^ (addr_u32 >> 9)) as usize) & (L1_CACHE_LEN - 1);
        let cached = self.l1_cache[cidx];
        if cached.0 == addr_u32 {
            let slot = cached.1;
            let votes = &mut self.endpoint_votes[slot as usize];
            if hit {
                let first_hit = votes.0 == 0;
                votes.0 += 1;
                if first_hit {
                    self.require_update(address);
                }
            } else {
                votes.1 += 1;
            }
            self.last_endpoint_addr = address;
            self.last_endpoint_slot = slot;
            return;
        }
        let word_idx = address >> 6;
        let bit = 1_u64 << (address & 63);
        let slot = if self.endpoint[word_idx] & bit == 0 {
            let brick = word_idx >> 3;
            let eword = &mut self.endpoint_brick_mask[brick >> 6];
            let ebit = 1_u64 << (brick & 63);
            if *eword & ebit == 0 {
                *eword |= ebit;
                self.touched_endpoint_bricks.push(brick as u32);
            }
            self.endpoint[word_idx] |= bit;
            if hit && self.prob[word_idx] & bit == 0 {
                self.prob[word_idx] |= bit;
                self.prob_brick_mask[brick >> 6] |= ebit;
            }
            let new_slot = u32::try_from(self.endpoints.len()).expect("map capacity fits i32");
            self.endpoint_votes.push((u32::from(hit), u32::from(!hit)));
            self.endpoints.push(EndpointGeom {
                start,
                cell,
                local,
                address: addr_u32,
            });
            self.table_insert(address, new_slot);
            new_slot
        } else {
            let existing = self.table_get(address);
            let votes = &mut self.endpoint_votes[existing as usize];
            if hit {
                let first_hit = votes.0 == 0;
                votes.0 += 1;
                if first_hit {
                    self.require_update(address);
                }
            } else {
                votes.1 += 1;
            }
            existing
        };
        self.l1_cache[cidx] = (addr_u32, slot);
        self.last_endpoint_addr = address;
        self.last_endpoint_slot = slot;
    }

    #[cfg(test)]
    pub(super) fn endpoint(&mut self, address: usize, start: Vector3<f64>, hit: bool) {
        let cell = [
            start.x.floor() as i32,
            start.y.floor() as i32,
            start.z.floor() as i32,
        ];
        self.endpoint_at(address, [start.x, start.y, start.z], cell, cell, hit);
    }

    /// 3D `8×8×8`-brick DDA with register-cached `4×4×4` sub-brick bitmasks and
    /// brick-level `endpoint` / `prob` skip masks.
    #[allow(clippy::too_many_lines)]
    pub(super) fn trace_brick(
        &mut self,
        camera_cell: [i32; 3],
        camera_address: usize,
        size: [i32; 3],
        bnx: usize,
        bny: usize,
    ) {
        let sx = size[0];
        let sy = size[1];
        let sz = size[2];
        let cam_word = camera_address >> 6;
        let cam_mask_bit = 1_u64 << (camera_address & 63);
        let n_endpoints = self.endpoints.len();
        for i in 0..n_endpoints {
            let end_address = self.endpoints[i].address as usize;
            if end_address == camera_address {
                // The reverse DDA excludes the camera cell, even for a zero-length ray.
                self.first_visit(camera_address, i as u32);
                continue;
            }
            self.endpoint_votes[i].1 += 1;
            if !self.first_visit(end_address, i as u32) {
                continue;
            }
            let start = self.endpoints[i].start;
            let cell = self.endpoints[i].cell;
            let [mut lx, mut ly, mut lz] = self.endpoints[i].local;
            let dx = camera_cell[0] - cell[0];
            let dy = camera_cell[1] - cell[1];
            let dz = camera_cell[2] - cell[2];
            let step_x = dx.signum();
            let step_y = dy.signum();
            let step_z = dz.signum();
            let delta = [
                self.inv_lut[dx.unsigned_abs() as usize],
                self.inv_lut[dy.unsigned_abs() as usize],
                self.inv_lut[dz.unsigned_abs() as usize],
            ];
            let mut next_t = [
                intbound_fast(start[0], f64::from(cell[0]), dx, delta[0]),
                intbound_fast(start[1], f64::from(cell[1]), dy, delta[1]),
                intbound_fast(start[2], f64::from(cell[2]), dz, delta[2]),
            ];

            // Cache active `4×4×4` sub-brick words in registers across consecutive steps.
            let mut word_idx = end_address >> 6;
            let mut bit_pos = end_address & 63;
            let mut orig_visited = self.visited[word_idx];
            let mut cur_visited = orig_visited;
            let init_brick = word_idx >> 3;
            let init_word = init_brick >> 6;
            let init_mask = 1_u64 << (init_brick & 63);
            let cam_mask = if word_idx == cam_word {
                cam_mask_bit
            } else {
                0
            };
            let mut stop_mask = cur_visited | cam_mask;
            let mut cur_ep = if self.endpoint_brick_mask[init_word] & init_mask != 0 {
                self.endpoint[word_idx] & !cam_mask
            } else {
                0
            };
            let mut cur_prob = if self.prob_brick_mask[init_word] & init_mask != 0 {
                self.prob[word_idx]
            } else {
                0
            };

            loop {
                let crossed_sub = if next_t[0] < next_t[1] {
                    if next_t[0] < next_t[2] {
                        next_t[0] += delta[0];
                        let old = lx;
                        lx += step_x;
                        if ((old ^ lx) & !3) == 0 && lx != sx {
                            bit_pos = (bit_pos as isize + step_x as isize) as usize;
                            false
                        } else {
                            if lx == sx {
                                lx = 0;
                            } else if lx < 0 {
                                lx = sx - 1;
                            }
                            true
                        }
                    } else {
                        next_t[2] += delta[2];
                        let old = lz;
                        lz += step_z;
                        if ((old ^ lz) & !3) == 0 && lz != sz {
                            bit_pos = (bit_pos as isize + (step_z as isize) * 16) as usize;
                            false
                        } else {
                            if lz == sz {
                                lz = 0;
                            } else if lz < 0 {
                                lz = sz - 1;
                            }
                            true
                        }
                    }
                } else if next_t[1] < next_t[2] {
                    next_t[1] += delta[1];
                    let old = ly;
                    ly += step_y;
                    if ((old ^ ly) & !3) == 0 && ly != sy {
                        bit_pos = (bit_pos as isize + (step_y as isize) * 4) as usize;
                        false
                    } else {
                        if ly == sy {
                            ly = 0;
                        } else if ly < 0 {
                            ly = sy - 1;
                        }
                        true
                    }
                } else {
                    next_t[2] += delta[2];
                    let old = lz;
                    lz += step_z;
                    if ((old ^ lz) & !3) == 0 && lz != sz {
                        bit_pos = (bit_pos as isize + (step_z as isize) * 16) as usize;
                        false
                    } else {
                        if lz == sz {
                            lz = 0;
                        } else if lz < 0 {
                            lz = sz - 1;
                        }
                        true
                    }
                };

                if crossed_sub {
                    if cur_visited != orig_visited {
                        self.visited[word_idx] = cur_visited;
                        let prev_brick = word_idx >> 3;
                        let bword = &mut self.visited_page_mask[prev_brick >> 6];
                        let bbit = 1_u64 << (prev_brick & 63);
                        if *bword & bbit == 0 {
                            *bword |= bbit;
                            self.touched_visited_bricks.push(prev_brick as u32);
                        }
                    }
                    let ux = lx as usize;
                    let uy = ly as usize;
                    let uz = lz as usize;
                    let new_brick = ((uz >> 3) * bny + (uy >> 3)) * bnx + (ux >> 3);
                    let sub = (uz & 4) | ((uy & 4) >> 1) | ((ux & 4) >> 2);
                    word_idx = (new_brick << 3) | sub;
                    bit_pos = ((uz & 3) << 4) | ((uy & 3) << 2) | (ux & 3);
                    orig_visited = self.visited[word_idx];
                    cur_visited = orig_visited;
                    let bw = new_brick >> 6;
                    let bb = 1_u64 << (new_brick & 63);
                    let cm = if word_idx == cam_word {
                        cam_mask_bit
                    } else {
                        0
                    };
                    stop_mask = cur_visited | cm;
                    cur_ep = if self.endpoint_brick_mask[bw] & bb != 0 {
                        self.endpoint[word_idx] & !cm
                    } else {
                        0
                    };
                    cur_prob = if self.prob_brick_mask[bw] & bb != 0 {
                        self.prob[word_idx]
                    } else {
                        0
                    };
                }

                let cell_bit = 1_u64 << bit_pos;
                let ep_slot = if cur_ep & cell_bit != 0 {
                    let a = (word_idx << 6) | bit_pos;
                    let slot = self.table_get(a);
                    self.endpoint_votes[slot as usize].1 += 1;
                    slot
                } else {
                    EMPTY_ADDR
                };
                if stop_mask & cell_bit != 0 {
                    if cur_visited != orig_visited {
                        self.visited[word_idx] = cur_visited;
                        let prev_brick = word_idx >> 3;
                        let bword = &mut self.visited_page_mask[prev_brick >> 6];
                        let bbit = 1_u64 << (prev_brick & 63);
                        if *bword & bbit == 0 {
                            *bword |= bbit;
                            self.touched_visited_bricks.push(prev_brick as u32);
                        }
                    }
                    break;
                }
                cur_visited |= cell_bit;
                self.cell_count += 1;
                if cur_prob & cell_bit != 0 {
                    self.updates.push(((word_idx << 6) | bit_pos, ep_slot));
                }
            }
        }
    }

    #[cfg(test)]
    pub(super) fn trace(&mut self, camera: Vector3<f64>, address: impl Fn(Vector3<i32>) -> usize) {
        let camera_cell = camera.map(|v| v.floor() as i32);
        let camera_address = address(camera_cell);
        for i in 0..self.endpoints.len() {
            let end_address = self.endpoints[i].address as usize;
            if end_address == camera_address {
                self.first_visit(camera_address, i as u32);
                continue;
            }
            self.endpoint_votes[i].1 += 1;
            if !self.first_visit(end_address, i as u32) {
                continue;
            }
            let start = Vector3::from(self.endpoints[i].start);
            for cell in RayCaster::new(start, camera_cell).skip(1) {
                let a = address(cell);
                let ep_slot = if self.is_endpoint(a) {
                    let slot = self.table_get(a);
                    self.endpoint_votes[slot as usize].1 += 1;
                    slot
                } else {
                    EMPTY_ADDR
                };
                if !self.first_visit(a, ep_slot) {
                    break;
                }
            }
        }
    }

    #[inline]
    pub(super) fn votes_for_slot(&self, slot: u32) -> (usize, usize) {
        if slot == EMPTY_ADDR {
            (0, 1)
        } else {
            let (hits, misses) = self.endpoint_votes[slot as usize];
            (hits as usize, misses as usize)
        }
    }

    #[cfg(test)]
    #[inline]
    pub(super) fn votes(&self, address: usize) -> (usize, usize) {
        if self.is_endpoint(address) {
            let (hits, misses) = self.endpoint_votes[self.table_get(address) as usize];
            (hits as usize, misses as usize)
        } else {
            (0, 1)
        }
    }

    #[cfg(test)]
    #[inline]
    fn is_endpoint(&self, address: usize) -> bool {
        self.endpoint[address >> 6] & (1_u64 << (address & 63)) != 0
    }
}

#[inline]
fn intbound_fast(s: f64, cell_f: f64, ds: i32, inv_abs_ds: f64) -> f64 {
    if ds == 0 {
        return f64::INFINITY;
    }
    let frac = s - cell_f;
    let rem = if ds > 0 {
        if frac == 1.0 { 1.0 } else { 1.0 - frac }
    } else if frac == 0.0 {
        1.0
    } else {
        frac
    };
    rem * inv_abs_ds
}

#[cfg(test)]
struct RayCaster {
    cell: Vector3<i32>,
    end: Vector3<i32>,
    step: Vector3<i32>,
    t_max: Vector3<f64>,
    t_delta: Vector3<f64>,
}

#[cfg(test)]
fn intbound(s: f64, ds: f64) -> f64 {
    if ds < 0. {
        return intbound(-s, -ds);
    }
    let s = (s.fract() + 1.).fract();
    (1. - s) / ds
}

#[cfg(test)]
impl RayCaster {
    fn new(start: Vector3<f64>, end: Vector3<i32>) -> Self {
        let cell = start.map(|v| v.floor() as i32);
        let direction = end - cell;
        let step = direction.map(i32::signum);
        Self {
            cell,
            end,
            step,
            t_max: Vector3::from_fn(|i, _| intbound(start[i], f64::from(direction[i]))),
            t_delta: Vector3::from_fn(|i, _| f64::from(step[i]) / f64::from(direction[i])),
        }
    }
}

#[cfg(test)]
impl Iterator for RayCaster {
    type Item = Vector3<i32>;
    fn next(&mut self) -> Option<Self::Item> {
        if self.cell == self.end {
            return None;
        }
        let result = self.cell;
        let axis = if self.t_max.x < self.t_max.y {
            if self.t_max.x < self.t_max.z { 0 } else { 2 }
        } else if self.t_max.y < self.t_max.z {
            1
        } else {
            2
        };
        self.cell[axis] += self.step[axis];
        self.t_max[axis] += self.t_delta[axis];
        Some(result)
    }
}
