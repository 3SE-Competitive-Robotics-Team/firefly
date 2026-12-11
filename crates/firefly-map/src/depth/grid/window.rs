use super::{GridMap, Index, OBSTACLE_FLAG};
use crate::VoxelBox;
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
        let a = address as i32;
        let local = Index::new(
            a % self.size.x,
            (a / self.size.x) % self.size.y,
            a / (self.size.x * self.size.y),
        );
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
        for z in low.z..low.z + dims.z {
            for y in low.y..low.y + dims.y {
                let id = Index::new(low.x, y, z);
                for (_, at, len) in ring_row(id, self.size, dims.x) {
                    self.occupancy[at..at + len].fill(self.clamp_min_log);
                    self.evidence.clear_range(at, at + len);
                }
            }
        }
        self.clear_inflated_slab(low, dims);
        dims.product() as usize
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

/// Physical spans of an x-fastest ring row and their offsets from the world-space start.
fn ring_row(id: Index, size: Index, width: i32) -> [(i32, usize, usize); 2] {
    let p = id.zip_map(&size, i32::rem_euclid);
    let row = (p.z * size.y + p.y) * size.x;
    let first = width.min(size.x - p.x);
    [
        (0, (row + p.x) as usize, first as usize),
        (first, row as usize, (width - first) as usize),
    ]
}
