use super::{
    DepthImage, FrameStats, MappingParameters,
    config::{DepthSampling, invalid, logit},
    raycast::FrameRays,
};
use crate::{
    Evidence, ObservedSpace, VoxelBox,
    observed::{EvidenceBuffer, brick_address, brick_capacity, brick_dims},
};
use firefly_error::Result;
use nalgebra::{Isometry3, Matrix3, Vector3};
use std::time::{Duration, Instant};

mod window;

const OBSTACLE_FLAG: u16 = 32767;
type Index = Vector3<i32>;

/// Local probabilistic map. Call depth reception and timer callbacks sequentially.
/// The raw buffer order matches C++: x is the fastest-varying coordinate.
pub(super) struct GridMap {
    collision_revision: u64,
    parameters: MappingParameters,
    resolution_inv: f64,
    size: Index,
    brick_dims: [usize; 3],
    inf_size: Index,
    inf_grid: i32,
    window: Option<VoxelBox>,
    inf_window: Option<VoxelBox>,
    prob_hit_log: f64,
    prob_miss_log: f64,
    clamp_min_log: f64,
    clamp_max_log: f64,
    min_occupancy_log: f64,
    occupancy: Vec<f64>,
    evidence: EvidenceBuffer,
    inflate: Vec<u16>,
    collision_bits: crate::grid::buffer::Buffer<u64>,
    rays: FrameRays,
    inflation_candidates: Vec<usize>,
    projected: Vec<Vector3<f64>>,
    u_dirs: Vec<Vector3<f64>>,
    camera_position: Vector3<f64>,
    camera_rotation: Matrix3<f64>,
    camera_to_body_rotation: Matrix3<f64>,
    camera_to_body_translation: Vector3<f64>,
    depth: Option<DepthImage>,
    has_first_depth: bool,
    #[cfg(test)]
    has_odom: bool,
    #[cfg(test)]
    pub(super) reference_wall: Option<(f64, f64)>,
    depth_phase: DepthPhase,
    last_occupancy_update_time: f64,
    depth_odom_timeout: bool,
}

#[derive(Clone, Copy, PartialEq, Eq)]
enum DepthPhase {
    Waiting,
    Pending,
    Integrated,
}

impl GridMap {
    /// `initMap`, including inflation-driven resolution adjustment.
    ///
    /// # Errors
    /// Rejects invalid parameters or dimensions outside the C++ signed-index range.
    pub(super) fn new(mut parameters: MappingParameters) -> Result<Self> {
        parameters.validate()?;
        let mut inf_grid = ((parameters.obstacles_inflation - 1e-5) / parameters.resolution).ceil();
        if inf_grid > 4. {
            inf_grid = 4.;
            parameters.resolution = parameters.obstacles_inflation / inf_grid;
        }
        if !parameters.resolution.is_finite() || parameters.resolution <= 0. || inf_grid < 0. {
            return Err(invalid("invalid effective resolution or inflation"));
        }
        let resolution_inv = 1. / parameters.resolution;
        let ranges =
            Vector3::from(parameters.local_update_range).map(|v| (v * resolution_inv).ceil());
        if ranges
            .iter()
            .any(|v| !v.is_finite() || *v < 1. || *v > f64::from(i32::MAX / 8))
        {
            return Err(invalid("local map dimensions exceed signed-index range"));
        }
        let half_range = ranges.map(|v| v as i32);
        let size = half_range * 2;
        let inf_grid = inf_grid as i32;
        let inf_size = size + Index::repeat(2 * inf_grid);
        let _capacity = Self::capacity(size)?;
        let inf_capacity = Self::capacity(inf_size)?;
        let bdims = brick_dims([size.x as usize, size.y as usize, size.z as usize]);
        let bcap = brick_capacity([size.x as usize, size.y as usize, size.z as usize]);
        let clamp_min_log = logit(parameters.p_min);
        let min_occupancy_log = logit(parameters.p_occ);
        let misses_saturate_at_free = parameters.p_miss <= 0.5 && clamp_min_log < min_occupancy_log;
        // `initMap` camera-to-body rotation, before extrinsicCallback overrides it.
        let rotation = Matrix3::new(0., 0., 1., -1., 0., 0., 0., -1., 0.);
        let max_dim = size.x.max(size.y).max(size.z) as usize;
        Ok(Self {
            collision_revision: 0,
            prob_hit_log: logit(parameters.p_hit),
            prob_miss_log: logit(parameters.p_miss),
            clamp_min_log,
            clamp_max_log: logit(parameters.p_max),
            min_occupancy_log,
            parameters,
            resolution_inv,
            size,
            brick_dims: bdims,
            inf_size,
            inf_grid,
            window: None,
            inf_window: None,
            occupancy: vec![clamp_min_log; bcap],
            evidence: EvidenceBuffer::new(bcap),
            inflate: vec![0; inf_capacity],
            collision_bits: crate::grid::buffer::Buffer::new(0, inf_capacity.div_ceil(64)),
            rays: FrameRays::new(bcap, max_dim, misses_saturate_at_free),
            inflation_candidates: Vec::new(),
            projected: Vec::new(),
            u_dirs: Vec::new(),
            camera_position: Vector3::zeros(),
            camera_rotation: Matrix3::identity(),
            camera_to_body_rotation: rotation,
            camera_to_body_translation: Vector3::zeros(),
            depth: None,
            has_first_depth: false,
            #[cfg(test)]
            has_odom: false,
            #[cfg(test)]
            reference_wall: None,
            depth_phase: DepthPhase::Waiting,
            last_occupancy_update_time: 0.,
            depth_odom_timeout: false,
        })
    }

    fn capacity(size: Index) -> Result<usize> {
        size.iter()
            .try_fold(1_usize, |n, &s| n.checked_mul(s as usize))
            .filter(|n| i32::try_from(*n).is_ok())
            .ok_or_else(|| invalid("map buffer exceeds signed-index range"))
    }

    /// Capture only the source pixels used for projection, in row-major order.
    /// `convert` maps a selected source value to depth units.
    /// # Errors
    /// Rejects empty dimensions and mismatched source storage.
    pub(super) fn sample_depth<T: Copy>(
        &self,
        width: usize,
        height: usize,
        source: &[T],
        convert: impl FnMut(T) -> u16,
    ) -> Result<DepthImage> {
        DepthImage::sample(width, height, source, self.sampling(), Vec::new(), convert)
    }

    pub(super) fn sampling(&self) -> DepthSampling {
        DepthSampling::for_map(&self.parameters)
    }

    pub(super) fn take_integrated_pixels(&mut self) -> Vec<u16> {
        if self.depth_phase == DepthPhase::Integrated
            && let Some(image) = self.depth.take()
        {
            return image.pixels;
        }
        Vec::new()
    }

    /// `depthPoseCallback`: pose is camera-to-world, and already paired with depth.
    /// # Errors
    /// Requires a matching sampling grid, a finite pose and indexable coordinates.
    #[cfg(test)]
    pub(super) fn depth_pose_callback(
        &mut self,
        depth: DepthImage,
        pose: Isometry3<f64>,
    ) -> Result<()> {
        depth.validate_sampling(DepthSampling::for_map(&self.parameters))?;
        self.validate_pose(&pose)?;
        self.camera_position = pose.translation.vector;
        self.camera_rotation = pose.rotation.to_rotation_matrix().into_inner();
        self.depth = Some(depth);
        self.depth_phase = DepthPhase::Pending;
        Ok(())
    }

    /// `depthOdomCallback`: compose body-to-world with camera-to-body extrinsics.
    /// # Errors
    /// Checks the sampling grid and pose as in `depth_pose_callback`.
    pub(super) fn depth_odom_callback(
        &mut self,
        depth: DepthImage,
        body_pose: Isometry3<f64>,
    ) -> Result<()> {
        depth.validate_sampling(DepthSampling::for_map(&self.parameters))?;
        let (position, rotation) = self.camera_pose_from_body(&body_pose)?;
        self.camera_position = position;
        self.camera_rotation = rotation;
        self.depth = Some(depth);
        self.depth_phase = DepthPhase::Pending;
        Ok(())
    }

    /// `extrinsicCallback`: camera-to-body transform.
    /// # Errors
    /// Rejects non-finite transforms or unsupported coordinate magnitudes.
    pub(super) fn extrinsic_callback(&mut self, camera_to_body: Isometry3<f64>) -> Result<()> {
        self.validate_pose(&camera_to_body)?;
        self.camera_to_body_rotation = camera_to_body.rotation.to_rotation_matrix().into_inner();
        self.camera_to_body_translation = camera_to_body.translation.vector;
        Ok(())
    }

    /// Independent odometry is ignored after the first synchronized depth pair.
    /// # Errors
    /// Rejects invalid poses before depth reception.
    #[cfg(test)]
    pub(super) fn odom_callback(&mut self, body_pose: Isometry3<f64>) -> Result<()> {
        if self.depth_phase != DepthPhase::Waiting {
            return Ok(());
        }
        let (position, rotation) = self.camera_pose_from_body(&body_pose)?;
        self.camera_position = position;
        self.camera_rotation = rotation;
        self.has_odom = true;
        Ok(())
    }

    fn validate_pose(&self, pose: &Isometry3<f64>) -> Result<()> {
        if !pose.to_homogeneous().iter().all(|x| x.is_finite())
            || !self.indexable(pose.translation.vector)
        {
            return Err(invalid("invalid camera pose"));
        }
        Ok(())
    }

    fn camera_pose_from_body(
        &self,
        body_pose: &Isometry3<f64>,
    ) -> Result<(Vector3<f64>, Matrix3<f64>)> {
        self.validate_pose(body_pose)?;
        // C++ composes rotation matrices after converting the body quaternion.
        let body_rotation = body_pose.rotation.to_rotation_matrix().into_inner();
        let position =
            body_rotation * self.camera_to_body_translation + body_pose.translation.vector;
        if !self.indexable(position) {
            return Err(invalid("camera position exceeds signed-index range"));
        }
        Ok((position, body_rotation * self.camera_to_body_rotation))
    }

    fn indexable(&self, point: Vector3<f64>) -> bool {
        point
            .iter()
            .all(|v| v.is_finite() && (v * self.resolution_inv).abs() < f64::from(i32::MAX / 4))
    }

    /// Tick the occupancy timer. A pending image uses `now` for its measurement stamp.
    /// Use `update_at` when the depth sensor and timer have distinct clocks.
    /// Returns whether an update was consumed, including the filter's empty first frame.
    /// # Errors
    /// Rejects invalid clock values or projected coordinates outside the signed-index range.
    #[fastrace::trace]
    pub(super) fn update_occupancy_callback(&mut self, now: f64) -> Result<bool> {
        Ok(self.update_at(now, now)?.is_some())
    }

    /// Integrate a paired image using its measurement stamp; the watchdog uses timer time.
    /// # Errors
    /// Both clocks must be finite and nonnegative.
    pub(super) fn update_at(&mut self, now: f64, measured_at: f64) -> Result<Option<FrameStats>> {
        if !now.is_finite() || now < 0. || !measured_at.is_finite() || measured_at < 0. {
            return Err(invalid("invalid map timer time"));
        }
        if self.depth_phase != DepthPhase::Pending {
            if self.depth_phase == DepthPhase::Integrated
                && now - self.last_occupancy_update_time > self.parameters.odom_depth_timeout
            {
                self.depth_odom_timeout = true;
            }
            return Ok(None);
        }
        let start = Instant::now();
        if let Err(error) = self.project_depth_image() {
            self.depth_phase = if self.window.is_some() {
                DepthPhase::Integrated
            } else {
                DepthPhase::Waiting
            };
            return Err(error);
        }
        self.last_occupancy_update_time = now;
        let projected = Instant::now();
        let cleared_voxels = self.move_ring_buffer();
        let moved = Instant::now();
        let mut raycast = Duration::ZERO;
        let mut inflation = Duration::ZERO;
        let mut voted_voxels = 0;
        if !self.projected.is_empty() {
            self.raycast_process(measured_at);
            let voted = Instant::now();
            raycast = voted - moved;
            voted_voxels = self.rays.cell_count;
            self.clear_and_inflate_local_map();
            inflation = voted.elapsed();
        }
        self.depth_phase = DepthPhase::Integrated;
        Ok(Some(FrameStats {
            measured_at,
            projection: projected - start,
            window: moved - projected,
            raycast,
            inflation,
            projected_rays: self.projected.len(),
            voted_voxels,
            cleared_voxels,
        }))
    }

    #[fastrace::trace]
    fn project_depth_image(&mut self) -> Result<()> {
        self.projected.clear();
        let Some(image) = &self.depth else {
            return Ok(());
        };
        let p = &self.parameters;
        if p.use_depth_filter && !self.has_first_depth {
            self.has_first_depth = true;
            return Ok(());
        }
        let sampling = DepthSampling::for_map(p);
        let inv_factor = 1. / p.k_depth_scaling_factor;
        let use_filter = p.use_depth_filter;
        let minimum = if use_filter {
            p.depth_filter_mindist
        } else {
            0.1
        };
        let inv_focal = [1. / p.fx, 1. / p.fy];
        let max_abs_coord = f64::from(i32::MAX / 4) * p.resolution;
        let cam = self.camera_position;
        let r0 = self.camera_rotation.column(0).into_owned();
        let r1 = self.camera_rotation.column(1).into_owned();
        let r2 = self.camera_rotation.column(2).into_owned();
        let (u_start, u_end, v_start, v_end, step) = sampling.bounds(image.width, image.height);
        if u_start >= u_end || v_start >= v_end {
            return Ok(());
        }
        let cols = (u_end - u_start).div_ceil(step);
        let rows = (v_end - v_start).div_ceil(step);
        self.projected.reserve(cols * rows);
        self.u_dirs.clear();
        self.u_dirs.extend((0..cols).map(|ci| {
            let u = u_start + ci * step;
            r0 * ((u as f64 - p.cx) * inv_focal[0])
        }));
        let packed = image.sampling.is_some();
        let width = image.width;
        let scale = p.k_depth_scaling_factor;
        for ri in 0..rows {
            let v = v_start + ri * step;
            let row_dir = r1 * ((v as f64 - p.cy) * inv_focal[1]) + r2;
            let row_base = if packed { ri * cols } else { v * width };
            for (ci, u_dir) in self.u_dirs.iter().enumerate() {
                let address = if packed {
                    row_base + ci
                } else {
                    row_base + u_start + ci * step
                };
                let raw = f64::from(image.pixels[address]);
                let depth = if use_filter {
                    raw * inv_factor
                } else {
                    raw / scale
                };
                if depth < minimum {
                    continue;
                }
                let dir = u_dir + row_dir;
                let point = Vector3::new(
                    dir.x.mul_add(depth, cam.x),
                    dir.y.mul_add(depth, cam.y),
                    dir.z.mul_add(depth, cam.z),
                );
                let in_fast_range = point.x.abs() < max_abs_coord
                    && point.y.abs() < max_abs_coord
                    && point.z.abs() < max_abs_coord;
                if !in_fast_range && !self.indexable(point) {
                    return Err(invalid("projected point exceeds signed-index range"));
                }
                self.projected.push(point);
            }
        }
        Ok(())
    }

    #[fastrace::trace]
    fn raycast_process(&mut self, measured_at: f64) {
        self.rays.clear();
        let (camera_cell, camera_address) = self.collect_ray_endpoints();
        self.rays.trace_brick(
            camera_cell,
            camera_address,
            [self.size.x, self.size.y, self.size.z],
            self.brick_dims[0],
            self.brick_dims[1],
        );
        self.apply_ray_updates(camera_address, measured_at);
    }

    #[allow(clippy::too_many_lines)]
    fn collect_ray_endpoints(&mut self) -> ([i32; 3], usize) {
        let sx = self.size.x;
        let sy = self.size.y;
        let sz = self.size.z;
        let window = self.window.expect("rays require a current window");
        let low_i64 = window.low();
        let end_i64 = window.end();
        let low = [
            i32::try_from(low_i64[0]).expect("validated mapper coordinates fit i32"),
            i32::try_from(low_i64[1]).expect("validated mapper coordinates fit i32"),
            i32::try_from(low_i64[2]).expect("validated mapper coordinates fit i32"),
        ];
        // Inside a window of one ring period each axis can wrap at most once.
        let base = [
            low[0] - low[0].rem_euclid(sx),
            low[1] - low[1].rem_euclid(sy),
            low[2] - low[2].rem_euclid(sz),
        ];
        let r = self.parameters.resolution;
        let res_inv = self.resolution_inv;
        let min_pos = [
            low_i64[0] as f64 * r,
            low_i64[1] as f64 * r,
            low_i64[2] as f64 * r,
        ];
        let max_pos = [
            end_i64[0] as f64 * r,
            end_i64[1] as f64 * r,
            end_i64[2] as f64 * r,
        ];
        let cam = self.camera_position;
        let min_delta = [min_pos[0] - cam.x, min_pos[1] - cam.y, min_pos[2] - cam.z];
        let max_delta = [max_pos[0] - cam.x, max_pos[1] - cam.y, max_pos[2] - cam.z];
        let r_eps = r * 1e-6;
        let bnx = self.brick_dims[0];
        let bny = self.brick_dims[1];
        let to_local_and_addr = |c: [i32; 3]| -> ([i32; 3], usize) {
            let mut lx = c[0] - base[0];
            if lx >= sx {
                lx -= sx;
            }
            let mut ly = c[1] - base[1];
            if ly >= sy {
                ly -= sy;
            }
            let mut lz = c[2] - base[2];
            if lz >= sz {
                lz -= sz;
            }
            (
                [lx, ly, lz],
                brick_address([lx as usize, ly as usize, lz as usize], bnx, bny),
            )
        };
        let clip_to_map = |point: Vector3<f64>| -> ([f64; 3], [i32; 3]) {
            let dx = point.x - cam.x;
            let dy = point.y - cam.y;
            let dz = point.z - cam.z;
            let mut t = 1.0_f64;
            if point.x >= max_pos[0] {
                t = t.min(max_delta[0] / dx);
            } else if point.x < min_pos[0] {
                t = t.min(min_delta[0] / dx);
            }
            if point.y >= max_pos[1] {
                t = t.min(max_delta[1] / dy);
            } else if point.y < min_pos[1] {
                t = t.min(min_delta[1] / dy);
            }
            if point.z >= max_pos[2] {
                t = t.min(max_delta[2] / dz);
            } else if point.z < min_pos[2] {
                t = t.min(min_delta[2] / dz);
            }
            let amax = dx.abs().max(dy.abs()).max(dz.abs());
            let nudge = r_eps / amax;
            let scale = (t - nudge).max(0.0);
            let s = [
                (cam.x + dx * scale) * res_inv,
                (cam.y + dy * scale) * res_inv,
                (cam.z + dz * scale) * res_inv,
            ];
            let c = [
                s[0].floor() as i32,
                s[1].floor() as i32,
                s[2].floor() as i32,
            ];
            (s, c)
        };
        for i in 0..self.projected.len() {
            let point = self.projected[i];
            let (start, cell, occupied) = if point.x >= min_pos[0]
                && point.x < max_pos[0]
                && point.y >= min_pos[1]
                && point.y < max_pos[1]
                && point.z >= min_pos[2]
                && point.z < max_pos[2]
            {
                let s = [point.x * res_inv, point.y * res_inv, point.z * res_inv];
                let c = [
                    s[0].floor() as i32,
                    s[1].floor() as i32,
                    s[2].floor() as i32,
                ];
                if (c[0].wrapping_sub(low[0]) as u32) < (sx as u32)
                    && (c[1].wrapping_sub(low[1]) as u32) < (sy as u32)
                    && (c[2].wrapping_sub(low[2]) as u32) < (sz as u32)
                {
                    (s, c, true)
                } else {
                    let (s, c) = clip_to_map(point);
                    (s, c, false)
                }
            } else {
                let (s, c) = clip_to_map(point);
                (s, c, false)
            };
            let (local, addr) = to_local_and_addr(cell);
            self.rays.endpoint_at(addr, start, cell, local, occupied);
        }
        let cam_s = [cam.x * res_inv, cam.y * res_inv, cam.z * res_inv];
        let camera_cell = [
            cam_s[0].floor() as i32,
            cam_s[1].floor() as i32,
            cam_s[2].floor() as i32,
        ];
        let (_, camera_address) = to_local_and_addr(camera_cell);
        (camera_cell, camera_address)
    }

    fn apply_ray_updates(&mut self, camera_address: usize, measured_at: f64) {
        self.inflation_candidates.clear();
        let check_expiry = self
            .parameters
            .occupied_max_age
            .is_some_and(|age| self.evidence.may_have_expired(measured_at, age));
        for i in 0..self.rays.updates.len() {
            let (address, slot) = self.rays.updates[i];
            let (hit, misses) = self.rays.votes_for_slot(slot);
            let update = if hit >= misses {
                self.prob_hit_log
            } else {
                self.prob_miss_log
            };
            if check_expiry {
                self.reset_expired_obstacle(address, measured_at);
            }
            let was_occupied = self.occupancy[address] >= self.min_occupancy_log;
            self.occupancy[address] =
                (self.occupancy[address] + update).clamp(self.clamp_min_log, self.clamp_max_log);
            if self.occupancy[address] == self.clamp_min_log {
                self.rays.saturated_free(address);
            }
            let occupied = self.occupancy[address] >= self.min_occupancy_log;
            if occupied != was_occupied
                || (occupied && self.clamp_min_log == self.min_occupancy_log)
            {
                self.inflation_candidates.push(address);
            }
            if occupied || hit > 0 {
                self.rays.clear_visited(address);
            }
            if occupied {
                if hit > 0 && update > 0. {
                    self.evidence.set(address, Evidence::Occupied(measured_at));
                }
            } else if hit > 0 {
                self.evidence.set(address, Evidence::Unknown);
            }
        }
        // Rays start at the sensor, but upstream's reverse iterator excludes that
        // cell. Retain this free-space evidence separately from its probability votes.
        if !self.projected.is_empty() && self.occupancy[camera_address] < self.min_occupancy_log {
            self.rays.mark_visited(camera_address);
        }
        self.evidence.mark_free_pages(
            self.rays.visited_page_mask(),
            &self.rays.visited,
            measured_at,
        );
    }

    #[fastrace::trace]
    fn clear_and_inflate_local_map(&mut self) {
        for i in 0..self.inflation_candidates.len() {
            let address = self.inflation_candidates[i];
            let id = self.address_to_index(address);
            let occupied = self.occupancy[address] >= self.min_occupancy_log;
            if occupied != (self.inflate[self.inf_address(id)] >= OBSTACLE_FLAG) {
                self.change_inf_buf(occupied, id);
            }
        }
    }

    /// Upstream point-cloud path: world coordinates, insertion only, no free-space rays.
    #[fastrace::trace]
    #[cfg(test)]
    pub(super) fn cloud_callback(&mut self, points: &[Vector3<f64>]) {
        if !self.has_odom || points.is_empty() {
            return;
        }
        self.move_ring_buffer();
        for &point in points {
            if point.iter().any(|v| v.is_nan()) || !self.is_in_buffer(point) {
                continue;
            }
            let id = self.position_to_index(point);
            let address = self.address(id);
            self.occupancy[address] = self.clamp_max_log;
            self.rays.require_update(address);
            self.evidence.set(address, Evidence::Unknown);
            if self.inflate[self.inf_address(id)] < OBSTACLE_FLAG
                && self.occupancy[address] >= self.min_occupancy_log
            {
                self.change_inf_buf(true, id);
            }
        }
    }

    fn reset_expired_obstacle(&mut self, address: usize, measured_at: f64) -> bool {
        if self.occupancy[address] >= self.min_occupancy_log
            && let Some(age) = self.parameters.occupied_max_age
            && let Evidence::Occupied(stamp) = self.evidence.get(address)
            && measured_at - stamp > age
        {
            self.occupancy[address] = self.clamp_min_log;
            self.evidence.set(address, Evidence::Unknown);
            let id = self.address_to_index(address);
            if self.inflate[self.inf_address(id)] >= OBSTACLE_FLAG {
                self.change_inf_buf(false, id);
            }
            return true;
        }
        false
    }

    /// Retire old online obstacles and apply one configured 2 Hz decay step.
    #[fastrace::trace]
    pub(super) fn fading_callback(&mut self, measured_at: Option<f64>) {
        if self.parameters.fading_time <= 0. && self.parameters.occupied_max_age.is_none() {
            return;
        }
        let reduce = if self.parameters.fading_time > 0. {
            (self.clamp_max_log - self.min_occupancy_log) / (self.parameters.fading_time * 2.)
        } else {
            0.
        };
        let expiry_time = measured_at.filter(|&now| {
            self.parameters
                .occupied_max_age
                .is_some_and(|age| self.evidence.may_have_expired(now, age))
        });
        if reduce == 0. && expiry_time.is_none() {
            return;
        }
        let low_threshold = self.clamp_min_log + reduce;
        let clamp_min = self.clamp_min_log;
        let min_occ = self.min_occupancy_log;
        let saturate_free = self.rays.misses_saturate_at_free();
        let can_clear_free = saturate_free && clamp_min < min_occ;
        let n_brick_words = self.rays.prob_brick_mask_len();
        for bw in 0..n_brick_words {
            let mut bricks = self.rays.prob_brick_mask_word(bw);
            while bricks != 0 {
                let local_b = bricks.trailing_zeros() as usize;
                bricks &= bricks - 1;
                let brick_id = (bw << 6) | local_b;
                let base_word = brick_id << 3;
                let mut brick_any = 0_u64;
                for sub in 0..8 {
                    let word = base_word + sub;
                    let orig_bits = self.rays.probability_word(word);
                    if orig_bits == 0 {
                        continue;
                    }
                    let mut remaining = orig_bits;
                    let mut cells = orig_bits;
                    let base_addr = word << 6;
                    while cells != 0 {
                        let bit_pos = cells.trailing_zeros() as usize;
                        cells &= cells - 1;
                        let address = base_addr | bit_pos;
                        let occ = self.occupancy[address];
                        if can_clear_free && occ == clamp_min {
                            remaining &= !(1_u64 << bit_pos);
                            continue;
                        }
                        if let Some(now) = expiry_time
                            && occ >= min_occ
                            && self.reset_expired_obstacle(address, now)
                        {
                            if saturate_free {
                                remaining &= !(1_u64 << bit_pos);
                            }
                            continue;
                        }
                        if reduce > 0. && occ > low_threshold {
                            let next_occ = occ - reduce;
                            self.occupancy[address] = next_occ;
                            if occ >= min_occ && next_occ < min_occ {
                                self.evidence.set(address, Evidence::Unknown);
                                self.change_inf_buf(false, self.address_to_index(address));
                            }
                        }
                    }
                    if remaining != orig_bits {
                        self.rays.set_probability_word(word, remaining);
                    }
                    brick_any |= remaining;
                }
                if brick_any == 0 && saturate_free {
                    self.rays.clear_prob_brick_flag(brick_id);
                }
            }
        }
    }

    fn set_inflation(&mut self, address: usize, count: u16) {
        let previous = std::mem::replace(&mut self.inflate[address], count);
        if (previous == 0) != (count == 0) {
            self.collision_bits[address / 64] ^= 1 << (address % 64);
            self.collision_revision = self.collision_revision.wrapping_add(1);
        }
    }

    fn change_inf_buf(&mut self, add: bool, id: Index) {
        let center = self.inf_address(id);
        let count = if add {
            self.inflate[center].wrapping_add(OBSTACLE_FLAG)
        } else {
            self.inflate[center].wrapping_sub(OBSTACLE_FLAG)
        };
        self.set_inflation(center, count);
        let size = self.inf_size.map(|v| v as usize);
        let start = (id - Index::repeat(self.inf_grid))
            .zip_map(&self.inf_size, i32::rem_euclid)
            .map(|v| v as usize);
        let width = (2 * self.inf_grid + 1) as usize;
        let first = width.min(size.x - start.x);
        let wrap = |v: usize, n: usize| if v >= n { v - n } else { v };
        for z in start.z..start.z + width {
            let plane = wrap(z, size.z) * size.y;
            for y in start.y..start.y + width {
                let row = (plane + wrap(y, size.y)) * size.x;
                if !self.change_inf_row(row + start.x, first, add)
                    || (first < width && !self.change_inf_row(row, width - first, add))
                {
                    // A removed neighbour had an invalid count. Upstream resets the map.
                    self.occupancy.fill(self.clamp_min_log);
                    self.evidence.clear();
                    self.inflate.fill(0);
                    self.collision_bits.fill(0);
                    self.collision_revision = self.collision_revision.wrapping_add(1);
                    return;
                }
            }
        }
    }

    fn change_inf_row(&mut self, start: usize, len: usize, add: bool) -> bool {
        let counts = &mut self.inflate[start..start + len];
        let delta = if add { 1 } else { u16::MAX };
        let boundary = u16::from(add);
        let mut changed = 0_u64;
        let mut offset = 0;
        let tail = if let Some((lanes, rest)) = counts.split_first_chunk_mut::<8>() {
            *lanes = lanes.map(|count| count.wrapping_add(delta));
            if lanes.contains(&boundary) {
                for (i, &count) in lanes.iter().enumerate() {
                    changed |= u64::from(count == boundary) << i;
                }
            }
            offset = 8;
            rest
        } else {
            &mut *counts
        };
        for (i, count) in tail.iter_mut().enumerate() {
            *count = count.wrapping_add(delta);
            changed |= u64::from(*count == boundary) << (i + offset);
        }
        if !add && counts.iter().any(|&n| n > 65000) {
            return false;
        }
        if changed != 0 {
            let bit = start % 64;
            self.collision_bits[start / 64] ^= changed << bit;
            if bit + len > 64 {
                self.collision_bits[start / 64 + 1] ^= changed >> (64 - bit);
            }
            self.collision_revision = self
                .collision_revision
                .wrapping_add(u64::from(changed.count_ones()));
        }
        true
    }

    /// C++ `getOccupancy`: 0 outside the window, -1 for an in-window virtual wall.
    #[must_use]
    #[cfg(test)]
    pub(super) fn occupancy_at(&self, position: Vector3<f64>) -> i32 {
        if !self.is_in_buffer(position) {
            return 0;
        }
        if self.virtual_wall(position) {
            return -1;
        }
        i32::from(
            self.occupancy[self.address(self.position_to_index(position))] > self.min_occupancy_log,
        )
    }

    /// C++ `getInflateOccupancy`: raw neighbor count including the obstacle flag.
    #[must_use]
    #[cfg(test)]
    pub(super) fn inflated_occupancy_at(&self, position: Vector3<f64>) -> i32 {
        if !self
            .inf_window
            .is_some_and(|b| self.contains_position(b, position))
        {
            return 0;
        }
        if self.virtual_wall(position) {
            return -1;
        }
        i32::from(self.inflate[self.inf_address(self.position_to_index(position))])
    }

    #[cfg(test)]
    fn virtual_wall(&self, position: Vector3<f64>) -> bool {
        self.reference_wall
            .is_some_and(|(ground, ceil)| position.z <= ground || position.z >= ceil)
    }

    #[must_use]
    pub(super) fn resolution(&self) -> f64 {
        self.parameters.resolution
    }
    #[must_use]
    #[cfg(test)]
    pub(super) fn initialized(&self) -> bool {
        self.window.is_some()
    }
    #[must_use]
    pub(super) fn odom_depth_timeout(&self) -> bool {
        self.depth_odom_timeout
    }
    #[must_use]
    #[cfg(test)]
    pub(super) fn projected_points(&self) -> &[Vector3<f64>] {
        &self.projected
    }
    /// Raw C++ ring-buffer layout; use `buffer_index` to locate a world point.
    #[must_use]
    #[cfg(test)]
    pub(super) fn occupancy_buffer(&self) -> Vec<f64> {
        let sx = self.size.x as usize;
        let sy = self.size.y as usize;
        let sz = self.size.z as usize;
        let bnx = self.brick_dims[0];
        let bny = self.brick_dims[1];
        let mut out = Vec::with_capacity(sx * sy * sz);
        for lz in 0..sz {
            for ly in 0..sy {
                for lx in 0..sx {
                    out.push(self.occupancy[brick_address([lx, ly, lz], bnx, bny)]);
                }
            }
        }
        out
    }

    /// Immutable evidence from real rays, retaining each voxel's measurement time.
    #[must_use]
    pub(super) fn observations(&self) -> Option<ObservedSpace> {
        self.window
            .map(|bounds| self.evidence.snapshot(self.resolution(), bounds))
    }

    #[must_use]
    pub(super) fn collision_snapshot(&self, bounds: VoxelBox) -> crate::CollisionSnapshot {
        crate::CollisionSnapshot::from_ring(
            bounds,
            self.inf_size.map(|v| v as usize).into(),
            &self.collision_bits,
        )
    }

    #[must_use]
    pub(super) fn collision_revision(&self) -> u64 {
        self.collision_revision
    }

    #[must_use]
    #[cfg(test)]
    pub(super) fn inflation_buffer(&self) -> &[u16] {
        &self.inflate
    }
    #[must_use]
    #[cfg(test)]
    pub(super) fn buffer_index(&self, position: Vector3<f64>) -> Option<usize> {
        self.is_in_buffer(position)
            .then(|| self.linear_address(self.position_to_index(position)))
    }
    /// Integer bounds are inclusive, matching `ringbuffer_*bound3i_`.
    #[must_use]
    pub(super) fn bounds(&self) -> Option<([i32; 3], [i32; 3])> {
        self.window
            .map(|b| (b.low().map(|v| v as i32), b.end().map(|v| (v - 1) as i32)))
    }

    /// Visit x-contiguous inflated runs within the occupancy window. Integer bounds are
    /// half-open; callers can preserve the exact lattice without serializing every voxel.
    /// Virtual walls remain a query-time constraint and are not included here.
    ///
    /// # Panics
    /// Panics if an internal row offset exceeds the grid's signed 32-bit width.
    pub(super) fn inflated_runs(&self) -> impl Iterator<Item = ([i32; 3], [i32; 3])> + '_ {
        let (low, high) = self.bounds().unwrap_or(([0; 3], [-1; 3]));
        let (low, high) = (Index::from(low), Index::from(high));
        (low.z..=high.z).flat_map(move |z| {
            (low.y..=high.y).flat_map(move |y| {
                let address = self.inf_address(Index::new(low.x, y, z));
                let stride = self.inf_size.x as usize;
                let offset = address % stride;
                let row = &self.inflate[address - offset..][..stride];
                let width = self.size.x as usize;
                let (before, after) = row.split_at(offset);
                let first = &after[..width.min(after.len())];
                let second = &before[..width - first.len()];
                occupied_runs(first, second).map(move |(start, end)| {
                    let x = |offset| low.x + i32::try_from(offset).expect("row width fits i32");
                    ([x(start), y, z], [x(end), y + 1, z + 1])
                })
            })
        })
    }
}

/// The two slices form one logical row across the ring-buffer seam.
fn occupied_runs<'a>(
    first: &'a [u16],
    second: &'a [u16],
) -> impl Iterator<Item = (usize, usize)> + 'a {
    let width = first.len() + second.len();
    let mut cells = first.iter().chain(second).copied().enumerate();
    std::iter::from_fn(move || {
        let (start, _) = cells.find(|&(_, count)| count != 0)?;
        let end = cells
            .find(|&(_, count)| count == 0)
            .map_or(width, |(i, _)| i);
        Some((start, end))
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn occupied_runs_preserve_every_boundary_across_the_ring_seam() {
        for mask in 0..256_u32 {
            let row: [u16; 8] = std::array::from_fn(|i| if mask & (1 << i) == 0 { 0 } else { 17 });
            let expected: Vec<_> = (0..row.len())
                .filter(|&i| row[i] != 0 && (i == 0 || row[i - 1] == 0))
                .map(|start| {
                    (
                        start,
                        start + row[start..].iter().take_while(|&&v| v != 0).count(),
                    )
                })
                .collect();
            for seam in 0..=row.len() {
                let (first, second) = row.split_at(seam);
                assert_eq!(occupied_runs(first, second).collect::<Vec<_>>(), expected);
            }
        }
    }
}
