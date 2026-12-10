use super::{GridMap, Index, OBSTACLE_FLAG};
use crate::VoxelBox;
use crate::observed::brick_address;
use nalgebra::Vector3;

impl GridMap {
    pub(super) fn position_to_index(&self, point: Vector3<f64>) -> Index {
        (point / self.parameters.resolution).map(|v| v.floor() as i32)
    }
    fn buffer_address(id: Index, size: Index) -> usize {
        let local = id.zip_map(&size, i32::rem_euclid);
        (size.x * size.y * local.z + size.x * local.y + local.x) as usize
    }
    pub(super) fn address(&self, id: Index) -> usize {
        let local = id.zip_map(&self.size, i32::rem_euclid);
        brick_address(
            [local.x as usize, local.y as usize, local.z as usize],
            self.brick_dims[0],
            self.brick_dims[1],
        )
    }
    #[cfg(test)]
    pub(super) fn linear_address(&self, id: Index) -> usize {
        Self::buffer_address(id, self.size)
    }
    pub(super) fn inf_address(&self, id: Index) -> usize {
        Self::buffer_address(id, self.inf_size)
    }
    pub(super) fn address_to_index(&self, address: usize) -> Index {
        let low = self
            .window
            .expect("fading occupied cells requires an initialized window")
            .low();
        let bnx = self.brick_dims[0];
        let bny = self.brick_dims[1];
        let brick = address >> 9;
        let bx = brick % bnx;
        let by = (brick / bnx) % bny;
        let bz = brick / (bnx * bny);
        let lx = ((bx << 3) | (((address >> 6) & 1) << 2) | (address & 3)) as i32;
        let ly = ((by << 3) | (((address >> 7) & 1) << 2) | ((address >> 2) & 3)) as i32;
        let lz = ((bz << 3) | (((address >> 8) & 1) << 2) | ((address >> 4) & 3)) as i32;
        let local = Index::new(lx, ly, lz);
        Index::from_fn(|i, _| {
            let low = i32::try_from(low[i]).expect("mapper bounds fit i32");
            low + (local[i] - low).rem_euclid(self.size[i])
        })
    }
    pub(super) fn contains_position(&self, bounds: VoxelBox, point: Vector3<f64>) -> bool {
        let r = self.parameters.resolution;
        point
            .iter()
            .enumerate()
            .all(|(i, &v)| v >= bounds.low()[i] as f64 * r && v < bounds.end()[i] as f64 * r)
            && bounds.contains(self.position_to_index(point).map(i64::from).into())
    }
    pub(super) fn is_in_buffer(&self, point: Vector3<f64>) -> bool {
        self.window
            .is_some_and(|b| self.contains_position(b, point))
    }
    pub(super) fn move_ring_buffer(&mut self) -> usize {
        let center = self
            .position_to_index(self.camera_position)
            .map(i64::from)
            .into();
        let bounds = |size: Index| {
            VoxelBox::centered(center, size.map(|n| n as usize).into())
                .expect("validated mapper coordinates and sizes fit i32")
        };
        let next = bounds(self.size);
        if self.window == Some(next) {
            return 0;
        }
        let mut cleared = 0;
        if let Some(old) = self.window {
            old.visit_difference(old.intersection(next), |slab| {
                cleared += self.clear_region(slab);
            });
        }
        self.window = Some(next);
        self.inf_window = Some(bounds(self.inf_size));
        self.collision_revision = self.collision_revision.wrapping_add(1);
        cleared
    }
    fn clear_region(&mut self, region: VoxelBox) -> usize {
        let low = Index::from(
            region
                .low()
                .map(|v| i32::try_from(v).expect("validated mapper window")),
        );
        let dims = Index::from(
            region
                .dimensions()
                .map(|v| i32::try_from(v).expect("region fits window")),
        );
        self.clear_bricks(low, dims);
        self.clear_inflated_slab(low, dims);
        dims.product() as usize
    }

    #[allow(clippy::too_many_lines)]
    fn clear_bricks(&mut self, low: Index, dims: Index) {
        // Clear occupancy & evidence brick-by-brick over the 1..=2 wrapped ring intervals per axis.
        let axis_ranges = |start: i32, len: i32, size: i32| -> [(usize, usize); 2] {
            let s = start.rem_euclid(size) as usize;
            let l = len as usize;
            let sz = size as usize;
            let first = l.min(sz - s);
            [(s, s + first), (0, l - first)]
        };
        let x_ranges = axis_ranges(low.x, dims.x, self.size.x);
        let y_ranges = axis_ranges(low.y, dims.y, self.size.y);
        let z_ranges = axis_ranges(low.z, dims.z, self.size.z);
        let bnx = self.brick_dims[0];
        let bny = self.brick_dims[1];
        let saturate_free = self.rays.misses_saturate_at_free();
        let clamp_min = self.clamp_min_log;
        for (zlo, zhi) in z_ranges {
            if zlo >= zhi {
                continue;
            }
            for bz in (zlo >> 3)..=((zhi - 1) >> 3) {
                let z0 = zlo.max(bz << 3) & 7;
                let z1 = zhi.min((bz + 1) << 3) - (bz << 3);
                let z_bits = ((1_u16 << z1) - (1_u16 << z0)) as u8;
                let zm = [z_bits & 0x0F, (z_bits >> 4) & 0x0F];
                for (ylo, yhi) in y_ranges {
                    if ylo >= yhi {
                        continue;
                    }
                    for by in (ylo >> 3)..=((yhi - 1) >> 3) {
                        let y0 = ylo.max(by << 3) & 7;
                        let y1 = yhi.min((by + 1) << 3) - (by << 3);
                        let y_bits = ((1_u16 << y1) - (1_u16 << y0)) as u8;
                        let ym = [y_bits & 0x0F, (y_bits >> 4) & 0x0F];
                        let brick_row = (bz * bny + by) * bnx;
                        for (xlo, xhi) in x_ranges {
                            if xlo >= xhi {
                                continue;
                            }
                            for bx in (xlo >> 3)..=((xhi - 1) >> 3) {
                                let x0 = xlo.max(bx << 3) & 7;
                                let x1 = xhi.min((bx + 1) << 3) - (bx << 3);
                                let brick_id = brick_row + bx;
                                let full_brick =
                                    x0 == 0 && x1 == 8 && y0 == 0 && y1 == 8 && z0 == 0 && z1 == 8;
                                if full_brick {
                                    self.evidence.clear_brick(brick_id);
                                    if self.rays.prob_brick_is_non_zero(brick_id) {
                                        let base_word = brick_id << 3;
                                        if saturate_free {
                                            for sub in 0..8 {
                                                let word_idx = base_word + sub;
                                                let mut active =
                                                    self.rays.probability_word(word_idx);
                                                if active != 0 {
                                                    let base = word_idx << 6;
                                                    while active != 0 {
                                                        let idx =
                                                            base + active.trailing_zeros() as usize;
                                                        active &= active - 1;
                                                        self.occupancy[idx] = clamp_min;
                                                        self.rays.saturated_free(idx);
                                                    }
                                                }
                                            }
                                            self.rays.clear_prob_brick_flag(brick_id);
                                        } else {
                                            let start = brick_id << 9;
                                            self.occupancy[start..start + 512].fill(clamp_min);
                                        }
                                    }
                                    continue;
                                }
                                let ev_non_zero = self.evidence.brick_is_non_zero(brick_id);
                                let prob_non_zero =
                                    !saturate_free || self.rays.prob_brick_is_non_zero(brick_id);
                                if !ev_non_zero && !prob_non_zero {
                                    continue;
                                }
                                let x_bits = ((1_u16 << x1) - (1_u16 << x0)) as u8;
                                let xm = [x_bits & 0x0F, (x_bits >> 4) & 0x0F];
                                let mut mask = [0_u64; 8];
                                for (sz_i, &zb) in zm.iter().enumerate() {
                                    if zb == 0 {
                                        continue;
                                    }
                                    for (sy_i, &yb) in ym.iter().enumerate() {
                                        if yb == 0 {
                                            continue;
                                        }
                                        for (sx_i, &xb) in xm.iter().enumerate() {
                                            if xb == 0 {
                                                continue;
                                            }
                                            mask[(sz_i << 2) | (sy_i << 1) | sx_i] =
                                                sub_brick_mask(xb, yb, zb);
                                        }
                                    }
                                }
                                if ev_non_zero {
                                    self.evidence.clear_brick_masked(brick_id, &mask);
                                }
                                if !prob_non_zero {
                                    continue;
                                }
                                let base_word = brick_id << 3;
                                for (sub, &m) in mask.iter().enumerate() {
                                    if m == 0 {
                                        continue;
                                    }
                                    let word_idx = base_word + sub;
                                    if saturate_free {
                                        let mut active = self.rays.probability_word(word_idx) & m;
                                        if active != 0 {
                                            let base = word_idx << 6;
                                            while active != 0 {
                                                let idx = base + active.trailing_zeros() as usize;
                                                active &= active - 1;
                                                self.occupancy[idx] = clamp_min;
                                                self.rays.saturated_free(idx);
                                            }
                                        }
                                    } else {
                                        let base = word_idx << 6;
                                        let mut bits = m;
                                        while bits != 0 {
                                            let idx = base + bits.trailing_zeros() as usize;
                                            bits &= bits - 1;
                                            self.occupancy[idx] = clamp_min;
                                        }
                                    }
                                }
                            }
                        }
                    }
                }
            }
        }
    }

    fn clear_inflated_slab(&mut self, low: Index, dims: Index) {
        // Remove inflated obstacles in the evicted slab using `collision_bits` to skip empty rows.
        let isx = self.inf_size.x;
        let isy = self.inf_size.y;
        let isz = self.inf_size.z;
        let ix0 = low.x.rem_euclid(isx);
        let ifirst_x = dims.x.min(isx - ix0) as usize;
        let isecond_x = (dims.x as usize) - ifirst_x;
        let iy0_start = low.y.rem_euclid(isy);
        let mut ilz = low.z.rem_euclid(isz);
        for dz in 0..dims.z {
            let z = low.z + dz;
            let iplane = (ilz * isy) as usize;
            let mut ily = iy0_start;
            for dy in 0..dims.y {
                let y = low.y + dy;
                let irow = (iplane + ily as usize) * isx as usize;
                let ispans = [
                    (0_i32, irow + ix0 as usize, ifirst_x),
                    (ifirst_x as i32, irow, isecond_x),
                ];
                for (offset, at, len) in ispans {
                    if len == 0 {
                        continue;
                    }
                    let mut pos = at;
                    let end = at + len;
                    while pos < end {
                        let bit = pos & 63;
                        let count = (64 - bit).min(end - pos);
                        let mask = if count == 64 {
                            u64::MAX
                        } else {
                            ((1_u64 << count) - 1) << bit
                        };
                        let mut active = self.collision_bits[pos >> 6] & mask;
                        if active != 0 {
                            let word_base = pos & !63;
                            while active != 0 {
                                let idx = word_base + active.trailing_zeros() as usize;
                                active &= active - 1;
                                if self.inflate[idx] >= OBSTACLE_FLAG {
                                    let dx = offset + (idx - at) as i32;
                                    self.change_inf_buf(false, Index::new(low.x + dx, y, z));
                                }
                            }
                        }
                        pos += count;
                    }
                }
                ily += 1;
                if ily == isy {
                    ily = 0;
                }
            }
            ilz += 1;
            if ilz == isz {
                ilz = 0;
            }
        }
    }
    pub(super) fn closest_point_in_map(&self, point: Vector3<f64>) -> Vector3<f64> {
        let bounds = self.window.expect("ray integration initializes the window");
        let direction = point - self.camera_position;
        let mut t = 1.0_f64;
        for i in 0..3 {
            if direction[i] == 0. {
                continue;
            }
            let edge = if direction[i] > 0. {
                bounds.end()[i]
            } else {
                bounds.low()[i]
            };
            t = t.min(
                (edge as f64 * self.parameters.resolution - self.camera_position[i]) / direction[i],
            );
        }
        // Stay on the ray and strictly inside the last measured voxel.
        self.camera_position
            + direction * (t - (self.parameters.resolution * 1e-6 / direction.amax())).max(0.)
    }
}

/// Build the 64-bit mask for a `4×4×4` sub-brick from 4-bit `(x, y, z)` axis masks.
#[inline]
const fn sub_brick_mask(xm: u8, ym: u8, zm: u8) -> u64 {
    let x = xm as u64;
    let xy = (((ym & 1) as u64) * x)
        | ((((ym >> 1) & 1) as u64) * (x << 4))
        | ((((ym >> 2) & 1) as u64) * (x << 8))
        | ((((ym >> 3) & 1) as u64) * (x << 12));
    (((zm & 1) as u64) * xy)
        | ((((zm >> 1) & 1) as u64) * (xy << 16))
        | ((((zm >> 2) & 1) as u64) * (xy << 32))
        | ((((zm >> 3) & 1) as u64) * (xy << 48))
}
