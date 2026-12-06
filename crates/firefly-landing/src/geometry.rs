//! 共面 H 图案角点与标定针孔几何；图案外接矩形具有四个实际白色凸角。
use crate::{Detection, Result, invalid};
use nalgebra::{Isometry3, Matrix3, Point3, Translation3, UnitQuaternion, Vector2, Vector3};
use serde::Deserialize;

#[derive(Clone, Debug, Deserialize)]
#[serde(default, deny_unknown_fields)]
pub struct Geometry {
    /// fx、fy、cx、cy，像素；默认匹配仿真 CIF、70.88° 垂直视场，实机使用标定值。
    pub intrinsics: [f64; 4],
    /// Brown–Conrady k1、k2、p1、p2、k3。
    pub distortion: [f64; 5],
    /// H 白色图案外接矩形尺寸（米），来自 rmuc2027 CAD 的共面顶点。
    pub marker_size: [f64; 2],
    pub max_reprojection_px: f64,
}

impl Default for Geometry {
    fn default() -> Self {
        let focal = 144. / (70.88_f64.to_radians() / 2.).tan();
        Self {
            intrinsics: [focal, focal, 175.5, 143.5],
            distortion: [0.; 5],
            marker_size: [0.163_496_61, 0.194_825_32],
            max_reprojection_px: 2.,
        }
    }
}

/// 标记中心位于输入相机位姿的参考系中；残差单位为像素。
#[derive(Clone, Copy, Debug)]
pub struct PlaneTarget {
    pub center: Vector3<f64>,
    pub reprojection_px: f64,
}

/// 四角从 H 的两根竖划确定横轴，首角和对角互换代表同一观测。
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct HOutline {
    /// 外接矩形，供水平坪面的重力辅助位置估计使用。
    pub rectangle: [[f64; 2]; 4],
    /// 轮廓凸包上的四个端点，保留透视缩短。
    pub corners: [[f64; 2]; 4],
}

/// 光学相机 ← H；另一等价解为右乘绕 H 的 Z 轴半周旋转。
pub struct MarkerPose {
    pub camera_from_h: Isometry3<f64>,
    pub reprojection_px: f64,
}

impl Geometry {
    /// Fit the pad plane to the observed corners and the enclosing rectangle.
    /// Hull corners retain perspective while the rectangle stabilizes small outlines.
    #[must_use]
    pub fn horizontal_outline(
        &self,
        outline: &HOutline,
        camera: &Isometry3<f64>,
    ) -> Option<PlaneTarget> {
        [outline.corners, outline.rectangle]
            .into_iter()
            .filter_map(|corners| self.horizontal_target(corners, camera))
            .min_by(|a, b| a.reprojection_px.total_cmp(&b.reprojection_px))
    }

    /// 从四角的标定射线恢复米制矩形的平移和三轴旋转，H 的正 Z 指向坪面上方。
    #[must_use]
    pub fn marker_pose(&self, outline: &HOutline) -> Option<MarkerPose> {
        let mut rays = [Vector3::zeros(); 4];
        for (ray, pixel) in rays.iter_mut().zip(outline.corners) {
            *ray = self.ray(Vector2::from(pixel))?.push(1.);
        }
        // A rectangle's diagonals share their midpoint in 3D. Fix the first depth
        // to one, solve for the other three, then recover scale from both edges.
        let depths = Matrix3::from_columns(&[rays[1], -rays[2], rays[3]])
            .lu()
            .solve(&rays[0])?;
        if !depths.iter().all(|d| d.is_finite() && *d > 0.) {
            return None;
        }
        let points = [
            rays[0],
            rays[1] * depths.x,
            rays[2] * depths.y,
            rays[3] * depths.z,
        ];
        let [w, h] = self.marker_size;
        let across = (points[1] - points[0] + points[2] - points[3]) / (2. * w);
        let along = (points[0] - points[3] + points[1] - points[2]) / (2. * h);
        let scale = 2. / (across.norm() + along.norm());
        let normal = across.cross(&along).try_normalize(1e-9)?;
        let x_axis = (across + along.cross(&normal)).try_normalize(1e-9)?;
        let axes = Matrix3::from_columns(&[x_axis, normal.cross(&x_axis), normal]);
        let center = points.into_iter().sum::<Vector3<f64>>() * (scale / 4.);
        if normal.dot(&center) >= 0. {
            return None;
        }
        let pose = Isometry3::from_parts(
            Translation3::from(center),
            UnitQuaternion::from_matrix(&axes),
        );
        let mut error = 0.;
        for (ray, (x, y)) in rays.iter().zip([(-w, h), (w, h), (w, -h), (-w, -h)]) {
            let point = pose * Point3::new(x / 2., y / 2., 0.);
            if point.z <= 0. {
                return None;
            }
            error += ((point.x / point.z - ray.x) * self.intrinsics[0]).powi(2)
                + ((point.y / point.z - ray.y) * self.intrinsics[1]).powi(2);
        }
        let rms = (error / 4.).sqrt();
        (rms <= self.max_reprojection_px).then_some(MarkerPose {
            camera_from_h: pose,
            reprojection_px: rms,
        })
    }
    /// Fit the rectangle on a horizontal support plane using odometry gravity.
    /// Orthogonal Procrustes keeps front-facing planar depth stable under pixel noise.
    /// The H pattern retains its 180-degree heading ambiguity.
    #[must_use]
    #[allow(clippy::many_single_char_names)]
    pub fn horizontal_target(
        &self,
        corners: [[f64; 2]; 4],
        world_camera: &Isometry3<f64>,
    ) -> Option<PlaneTarget> {
        let [w, h] = self.marker_size;
        let object = [
            Vector2::new(-w / 2., -h / 2.),
            Vector2::new(w / 2., -h / 2.),
            Vector2::new(w / 2., h / 2.),
            Vector2::new(-w / 2., h / 2.),
        ];
        let mut rays = [Vector2::zeros(); 4];
        for (i, pixel) in corners.into_iter().enumerate() {
            let pixel = self.ray(Vector2::from(pixel))?;
            let direction = world_camera.rotation * Vector3::new(pixel.x, pixel.y, 1.);
            if direction.z >= -0.2 {
                return None;
            }
            rays[i] = direction.xy() / direction.z;
        }
        let center = rays.iter().copied().sum::<Vector2<f64>>() / 4.;
        let origin = world_camera.translation.vector;
        let mut best: Option<PlaneTarget> = None;
        for shift in 0..2 {
            let mut covariance = nalgebra::Matrix2::zeros();
            for i in 0..4 {
                covariance -= (rays[(i + shift) % 4] - center) * object[i].transpose();
            }
            let svd = covariance.svd(true, true);
            let rotation = svd.u? * svd.v_t?;
            let scale =
                svd.singular_values.sum() / object.iter().map(Vector2::norm_squared).sum::<f64>();
            if !scale.is_finite() || scale <= 0. {
                continue;
            }
            let depth = 1. / scale;
            let position = origin - Vector3::new(center.x, center.y, 1.) * depth;
            let mut squared = 0.;
            for i in 0..4 {
                let xy = rotation * object[i];
                let world = position + Vector3::new(xy.x, xy.y, 0.);
                let camera = world_camera.inverse_transform_point(&Point3::from(world));
                if camera.z <= 0. {
                    squared = f64::INFINITY;
                    break;
                }
                let measured = self.ray(Vector2::from(corners[(i + shift) % 4]))?;
                squared += ((camera.x / camera.z - measured.x) * self.intrinsics[0]).powi(2)
                    + ((camera.y / camera.z - measured.y) * self.intrinsics[1]).powi(2);
            }
            let rms = (squared / 4.).sqrt();
            if rms <= self.max_reprojection_px
                && best
                    .as_ref()
                    .is_none_or(|old: &PlaneTarget| rms < old.reprojection_px)
            {
                best = Some(PlaneTarget {
                    center: position,
                    reprojection_px: rms,
                });
            }
        }
        best
    }

    /// # Errors
    /// 非有限标定、非正焦距/尺寸/门限。
    pub fn validate(&self) -> Result<()> {
        if !self
            .intrinsics
            .iter()
            .chain(self.distortion.iter())
            .chain(self.marker_size.iter())
            .chain([&self.max_reprojection_px])
            .all(|v| v.is_finite())
            || self.intrinsics[..2]
                .iter()
                .chain(self.marker_size.iter())
                .any(|&v| v <= 0.)
            || self.max_reprojection_px <= 0.
        {
            return Err(invalid("invalid landing camera/marker geometry"));
        }
        Ok(())
    }

    fn ray(&self, pixel: Vector2<f64>) -> Option<Vector2<f64>> {
        let [fx, fy, cx, cy] = self.intrinsics;
        let distorted = Vector2::new((pixel.x - cx) / fx, (pixel.y - cy) / fy);
        let mut point = distorted;
        let [k1, k2, p1, p2, k3] = self.distortion;
        for _ in 0..12 {
            let r2 = point.norm_squared();
            let radial = 1. + r2 * (k1 + r2 * (k2 + r2 * k3));
            if !radial.is_finite() || radial.abs() < 1e-9 {
                return None;
            }
            let tangent = Vector2::new(
                2. * p1 * point.x * point.y + p2 * (r2 + 2. * point.x * point.x),
                p1 * (r2 + 2. * point.y * point.y) + 2. * p2 * point.x * point.y,
            );
            point = (distorted - tangent) / radial;
        }
        point.iter().all(|v| v.is_finite()).then_some(point)
    }
}

/// Fit oriented rectangles to connected white H contours at three contrast levels.
/// Coordinates refer to pixel centers in the source image.
/// # Errors
/// The buffer length must match the image dimensions.
pub fn outline_candidates(
    gray: &[u8],
    width: usize,
    height: usize,
    detection: Detection,
) -> Result<Vec<HOutline>> {
    if width.checked_mul(height) != Some(gray.len()) {
        return Err(invalid("corner image dimensions"));
    }
    let [x0, y0, x1, y1] = detection.bounds;
    let margin = ((x1 - x0).max(y1 - y0) * 0.1).ceil();
    let left = (x0 - margin).max(0.) as usize;
    let top = (y0 - margin).max(0.) as usize;
    let right = (x1 + margin).min(width as f32) as usize;
    let bottom = (y1 + margin).min(height as f32) as usize;
    let (rw, rh) = (right.saturating_sub(left), bottom.saturating_sub(top));
    let mut candidates = Vec::new();
    if rw <= 12 || rh <= 12 {
        return Ok(candidates);
    }
    let pixels: Vec<u8> = (top..bottom)
        .flat_map(|y| gray[y * width + left..y * width + right].iter().copied())
        .collect();
    let low = *pixels.iter().min().unwrap_or(&0);
    let high = *pixels.iter().max().unwrap_or(&0);
    if high - low >= 40 {
        for percent in [85, 95, 65] {
            let threshold = low + (u16::from(high - low) * percent / 100) as u8;
            if let Some(mut outline) = largest_h(&pixels, rw, rh, threshold) {
                for p in outline.rectangle.iter_mut().chain(&mut outline.corners) {
                    p[0] += left as f64;
                    p[1] += top as f64;
                }
                if !candidates.contains(&outline) {
                    candidates.push(outline);
                }
            }
        }
    }
    Ok(candidates)
}

/// Return the first fitted white-H outline in brightness-priority order.
/// # Errors
/// The buffer length must match the image dimensions.
pub fn refine_corners(
    gray: &[u8],
    width: usize,
    height: usize,
    detection: Detection,
) -> Result<Option<[[f64; 2]; 4]>> {
    Ok(outline_candidates(gray, width, height, detection)?
        .into_iter()
        .next()
        .map(|o| o.rectangle))
}

/// 外接矩形按亮度门限排列，像素坐标与原图一致。
/// # Errors
/// 输入长度须与宽高一致。
pub fn corner_candidates(
    gray: &[u8],
    width: usize,
    height: usize,
    detection: Detection,
) -> Result<Vec<[[f64; 2]; 4]>> {
    Ok(outline_candidates(gray, width, height, detection)?
        .into_iter()
        .map(|o| o.rectangle)
        .collect())
}

fn largest_h(pixels: &[u8], rw: usize, rh: usize, threshold: u8) -> Option<HOutline> {
    let mut visited = vec![false; pixels.len()];
    let mut best: Option<(usize, HOutline)> = None;
    for seed in 0..pixels.len() {
        if visited[seed] || pixels[seed] <= threshold {
            continue;
        }
        let mut stack = vec![seed];
        let mut points = Vec::new();
        let mut count = 0;
        let mut boundary = false;
        visited[seed] = true;
        while let Some(index) = stack.pop() {
            let (x, y) = (index % rw, index / rw);
            boundary |= x == 0 || y == 0 || x + 1 == rw || y + 1 == rh;
            count += 1;
            for neighbor in [
                x.checked_sub(1).map(|nx| y * rw + nx),
                (x + 1 < rw).then_some(index + 1),
                y.checked_sub(1).map(|ny| ny * rw + x),
                (y + 1 < rh).then_some(index + rw),
            ]
            .into_iter()
            .flatten()
            {
                if pixels[neighbor] <= threshold {
                    let fraction = f64::from(pixels[index] - threshold)
                        / f64::from(pixels[index] - pixels[neighbor]);
                    let center = Vector2::new(x as f64, y as f64);
                    let outside = Vector2::new((neighbor % rw) as f64, (neighbor / rw) as f64);
                    points.push(center.lerp(&outside, fraction));
                } else if !visited[neighbor] {
                    visited[neighbor] = true;
                    stack.push(neighbor);
                }
            }
        }
        if boundary || count < 40 {
            continue;
        }
        if best.as_ref().is_some_and(|(size, _)| *size >= count) {
            continue;
        }
        let hull = convex_hull(points);
        if hull.len() < 4 || !(0.25..0.85).contains(&(count as f64 / polygon_area(&hull))) {
            continue;
        }
        let (center, width_axis, height_axis) = enclosing_rectangle(&hull);
        if width_axis.norm().min(height_axis.norm())
            < 0.55 * width_axis.norm().max(height_axis.norm())
        {
            continue;
        }
        let is_white = |p: Vector2<f64>| {
            let (x, y) = (p.x.round() as isize, p.y.round() as isize);
            (0..rw as isize).contains(&x)
                && (0..rh as isize).contains(&y)
                && pixels[y as usize * rw + x as usize] > threshold
        };
        if let Some((across, along)) = [(width_axis, height_axis), (height_axis, -width_axis)]
            .into_iter()
            .find(|&(u, v)| matches_h(|x, y| is_white(center + u * x + v * y)))
        {
            let u = across * 0.5;
            let v = along * 0.5;
            let rectangle = [
                center - u - v,
                center + u - v,
                center + u + v,
                center - u + v,
            ];
            let corners = rectangle.map(|p| {
                let nearest = hull
                    .iter()
                    .min_by(|a, b| {
                        (p - **a)
                            .norm_squared()
                            .total_cmp(&(p - **b).norm_squared())
                    })
                    .expect("convex hull has at least four vertices");
                [nearest.x, nearest.y]
            });
            best = Some((
                count,
                HOutline {
                    rectangle: rectangle.map(|p| [p.x, p.y]),
                    corners,
                },
            ));
        }
    }
    best.map(|(_, outline)| outline)
}

// Every minimum-area enclosing rectangle has a side parallel to a convex hull edge.
fn enclosing_rectangle(hull: &[Vector2<f64>]) -> (Vector2<f64>, Vector2<f64>, Vector2<f64>) {
    let mut best_area = f64::INFINITY;
    let mut rectangle = (Vector2::zeros(), Vector2::zeros(), Vector2::zeros());
    for (a, b) in hull.iter().zip(hull.iter().cycle().skip(1)) {
        let u = (b - a).normalize();
        let v = Vector2::new(-u.y, u.x);
        let mut min = Vector2::repeat(f64::INFINITY);
        let mut max = Vector2::repeat(f64::NEG_INFINITY);
        for p in hull {
            let local = Vector2::new(u.dot(p), v.dot(p));
            min = min.inf(&local);
            max = max.sup(&local);
        }
        let span = max - min;
        let area = span.x * span.y;
        if area < best_area {
            best_area = area;
            let middle = (min + max) * 0.5;
            rectangle = (u * middle.x + v * middle.y, u * span.x, v * span.y);
        }
    }
    rectangle
}

// Sample both rails, the central bridge and both open gaps in normalized marker coordinates.
fn matches_h(white: impl Fn(f64, f64) -> bool) -> bool {
    [-0.38, 0.38].into_iter().all(|x| {
        [-0.35, -0.2, 0., 0.2, 0.35]
            .into_iter()
            .filter(|&y| white(x, y))
            .count()
            >= 4
    }) && [-0.2, -0.1, 0., 0.1, 0.2]
        .into_iter()
        .filter(|&x| white(x, 0.))
        .count()
        >= 4
        && [-0.3, 0.3].into_iter().all(|y| {
            [-0.13, 0., 0.13]
                .into_iter()
                .filter(|&x| !white(x, y))
                .count()
                >= 2
        })
}

fn cross(a: Vector2<f64>, b: Vector2<f64>) -> f64 {
    a.x * b.y - a.y * b.x
}
fn convex_hull(mut points: Vec<Vector2<f64>>) -> Vec<Vector2<f64>> {
    points.sort_by(|a, b| a.x.total_cmp(&b.x).then(a.y.total_cmp(&b.y)));
    let mut hull: Vec<Vector2<f64>> = Vec::new();
    for point in &points {
        while hull.len() >= 2
            && cross(
                hull[hull.len() - 1] - hull[hull.len() - 2],
                *point - hull[hull.len() - 1],
            ) <= 0.
        {
            hull.pop();
        }
        hull.push(*point);
    }
    let lower = hull.len();
    for point in points.iter().rev().skip(1) {
        while hull.len() > lower
            && cross(
                hull[hull.len() - 1] - hull[hull.len() - 2],
                *point - hull[hull.len() - 1],
            ) <= 0.
        {
            hull.pop();
        }
        hull.push(*point);
    }
    hull.pop();
    hull
}
fn polygon_area(points: &[Vector2<f64>]) -> f64 {
    (0..points.len())
        .map(|i| cross(points[i], points[(i + 1) % points.len()]))
        .sum::<f64>()
        .abs()
        / 2.
}

#[cfg(test)]
mod tests {
    use super::*;

    fn pinhole_geometry() -> Geometry {
        Geometry {
            intrinsics: [215., 210., 170., 140.],
            distortion: [0.; 5],
            marker_size: [0.18, 0.21],
            max_reprojection_px: 1.5,
        }
    }

    #[test]
    fn horizontal_fit_recovers_center_with_tilt_and_pixel_noise() {
        use nalgebra::{Translation3, UnitQuaternion};
        let geometry = pinhole_geometry();
        for tilt in [0., 0.12] {
            let camera = Isometry3::from_parts(
                Translation3::new(0.07, -0.03, 0.8),
                UnitQuaternion::from_euler_angles(std::f64::consts::PI + tilt, -0.08, 0.4),
            );
            let [w, h] = geometry.marker_size;
            let corners = [
                [-w / 2., -h / 2.],
                [w / 2., -h / 2.],
                [w / 2., h / 2.],
                [-w / 2., h / 2.],
            ]
            .map(|[x, y]| {
                let p = camera.inverse_transform_point(&Point3::new(x, y, 0.));
                [
                    geometry.intrinsics[0] * p.x / p.z + geometry.intrinsics[2],
                    geometry.intrinsics[1] * p.y / p.z + geometry.intrinsics[3],
                ]
            });
            let PlaneTarget {
                center: position,
                reprojection_px: error,
            } = geometry.horizontal_target(corners, &camera).unwrap();
            assert!(position.norm() < 1e-8);
            assert!(error < 1e-8);
            let noisy = std::array::from_fn(|i| {
                [
                    corners[i][0] + if i % 2 == 0 { 0.12 } else { -0.1 },
                    corners[i][1] + if i < 2 { 0.08 } else { -0.1 },
                ]
            });
            let PlaneTarget {
                center: position,
                reprojection_px: error,
            } = geometry.horizontal_target(noisy, &camera).unwrap();
            assert!(position.norm() < 0.005);
            assert!(error < 0.2);
            assert!(
                geometry
                    .horizontal_target([[10., 10.]; 4], &camera)
                    .is_none()
            );
        }
    }
    #[test]
    fn small_rotated_h_uses_both_rails_bridge_and_gaps() {
        let detection = Detection {
            bounds: [0., 0., 48., 48.],
            confidence: 1.,
        };
        for angle in [0.0_f64, 0.44, 0.86, 1.57] {
            let (sin, cos) = angle.sin_cos();
            for pattern in ["H", "U", "T", "frame"] {
                let mut image = [0_u8; 48 * 48];
                for (index, pixel) in image.iter_mut().enumerate() {
                    let x = (index % 48) as f64 - 23.4;
                    let y = (index / 48) as f64 - 24.2;
                    let u = (x * cos + y * sin) / 15.;
                    let v = (y * cos - x * sin) / 18.;
                    let paint = match pattern {
                        "H" => u.abs() >= 0.28 || v.abs() <= 0.12,
                        "U" => u.abs() >= 0.28 || v >= 0.28,
                        "T" => u.abs() <= 0.12 || v <= -0.28,
                        _ => u.abs() >= 0.28 || v.abs() >= 0.28,
                    };
                    if u.abs() <= 0.5 && v.abs() <= 0.5 && paint {
                        *pixel = 255;
                    }
                }
                let corners = refine_corners(&image, 48, 48, detection).unwrap();
                assert_eq!(corners.is_some(), pattern == "H", "{angle}, {pattern}");
                if let Some(corners) = corners {
                    let center = corners.map(Vector2::from).into_iter().sum::<Vector2<f64>>() / 4.;
                    assert!((center - Vector2::new(23.4, 24.2)).norm() <= 1.);
                }
            }
        }
    }

    #[test]
    fn bright_solid_and_partial_h_are_rejected() {
        let detection = Detection {
            bounds: [5., 5., 95., 95.],
            confidence: 1.,
        };
        assert!(
            refine_corners(&[127; 10000], 100, 100, detection)
                .unwrap()
                .is_none()
        );
        let mut image = vec![0; 10000];
        for y in 20..80 {
            for x in 25..75 {
                image[y * 100 + x] = 255;
            }
        }
        assert!(
            refine_corners(&image, 100, 100, detection)
                .unwrap()
                .is_none()
        );
        for y in 30..70 {
            for x in 35..65 {
                if !(47..53).contains(&y) {
                    image[y * 100 + x] = 0;
                }
            }
        }
        assert!(
            refine_corners(&image, 100, 100, detection)
                .unwrap()
                .is_some()
        );
    }
    #[test]
    fn projective_h_recovers_translation_and_all_three_rotations_modulo_half_turn() {
        let geometry = pinhole_geometry();
        let [w, h] = geometry.marker_size;
        let pose = Isometry3::from_parts(
            Translation3::new(0.04, -0.07, 0.8),
            UnitQuaternion::from_euler_angles(2.76, -0.19, 0.62),
        );
        let corners = [(-w, h), (w, h), (w, -h), (-w, -h)].map(|(x, y)| {
            let p = pose * Point3::new(x / 2., y / 2., 0.);
            let [fx, fy, cx, cy] = geometry.intrinsics;
            [cx + fx * p.x / p.z, cy + fy * p.y / p.z]
        });
        for offset in [0, 2] {
            let ordered = std::array::from_fn(|i| corners[(i + offset) % 4]);
            let result = geometry
                .marker_pose(&HOutline {
                    rectangle: [[0.; 2]; 4],
                    corners: ordered,
                })
                .unwrap();
            let truth = if offset == 0 {
                pose.rotation
            } else {
                pose.rotation
                    * UnitQuaternion::from_axis_angle(&Vector3::z_axis(), std::f64::consts::PI)
            };
            assert!(result.camera_from_h.rotation.angle_to(&truth) < 1e-8);
            assert!(
                (result.camera_from_h.translation.vector - pose.translation.vector).norm() < 1e-8
            );
        }
        assert!(
            geometry
                .marker_pose(&HOutline {
                    rectangle: corners,
                    corners: [corners[0]; 4]
                })
                .is_none()
        );
    }
}
