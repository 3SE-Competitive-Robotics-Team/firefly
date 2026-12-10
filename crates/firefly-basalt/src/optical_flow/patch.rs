use super::patterns::{Pattern, Pattern52};

const fn build_dense_8x8_idx10() -> [usize; 52] {
    let mut out = [0_usize; 52];
    let mut i = 0;
    while i < 52 {
        let col = ((Pattern52::PATTERN_RAW[i][0] + 7) >> 1) as usize + 1;
        let row = ((Pattern52::PATTERN_RAW[i][1] + 7) >> 1) as usize + 1;
        out[i] = row * 10 + col;
        i += 1;
    }
    out
}

const fn build_dense_8x8_idx8() -> [usize; 52] {
    let mut out = [0_usize; 52];
    let mut i = 0;
    while i < 52 {
        let col = ((Pattern52::PATTERN_RAW[i][0] + 7) >> 1) as usize;
        let row = ((Pattern52::PATTERN_RAW[i][1] + 7) >> 1) as usize;
        out[i] = row * 8 + col;
        i += 1;
    }
    out
}

const DENSE_8X8_IDX10: [usize; 52] = build_dense_8x8_idx10();
const DENSE_8X8_IDX8: [usize; 52] = build_dense_8x8_idx8();

/// Precomputed `(base_x, phase_x, base_y, phase_y)` for `Pattern50` (`0.75 * Pattern52`)
/// relative to `(pos.x - 5.25, pos.y - 5.25)`.
const fn build_pattern50_meta() -> [(u8, u8, u8, u8); 52] {
    let mut out = [(0_u8, 0_u8, 0_u8, 0_u8); 52];
    let mut i = 0;
    while i < 52 {
        let kx = ((Pattern52::PATTERN_RAW[i][0] + 7) >> 1) as usize;
        let ky = ((Pattern52::PATTERN_RAW[i][1] + 7) >> 1) as usize;
        out[i] = (
            ((kx * 3) >> 1) as u8,
            (kx & 1) as u8,
            ((ky * 3) >> 1) as u8,
            (ky & 1) as u8,
        );
        i += 1;
    }
    out
}

const PATTERN50_META: [(u8, u8, u8, u8); 52] = build_pattern50_meta();

/// Lightweight 16-point 2-DOF pure-translation patch for coarse pyramid levels (`level >= 1`).
/// Matches the spatial aperture of `Pattern51` (`{-3, -1, +1, +3}`) or `Pattern50`/`Pattern52`
/// (`{-5, -2, +2, +5}`). Level 0 refines full 3-DOF SE(2) with the configured `Pattern`.
#[derive(Clone, Debug)]
pub(crate) struct CoarsePatch16 {
    inv_j0: [f32; 16],
    inv_j1: [f32; 16],
    h_inv_jt_data: [f32; 2],
    wide: bool,
    pub(crate) valid: bool,
}

impl CoarsePatch16 {
    #[inline]
    #[must_use]
    #[expect(
        clippy::too_many_lines,
        reason = "Builds 16-point gradients and closed-form 2x2 inverse Hessian"
    )]
    pub(crate) fn new(image: &Image<'_, u16>, pos: Vector2<f32>, wide: bool) -> Self {
        let max_x = image.w as f32 - 3.0;
        let max_y = image.h as f32 - 3.0;
        let span = if wide { 5.0_f32 } else { 3.0_f32 };
        let min_pos = 2.0 + span;
        if !(pos.x >= min_pos && pos.x < max_x - span && pos.y >= min_pos && pos.y < max_y - span) {
            return Self {
                inv_j0: [0.0; 16],
                inv_j1: [0.0; 16],
                h_inv_jt_data: [0.0; 2],
                wide,
                valid: false,
            };
        }
        let rel_offsets: [usize; 4] = if wide { [0, 3, 7, 10] } else { [0, 2, 4, 6] };
        let row_len = if wide { 14 } else { 10 };
        let origin_x = pos.x - span;
        let origin_y = pos.y - span;
        let ix0 = origin_x as usize;
        let iy0 = origin_y as usize;
        let dx = origin_x - ix0 as f32;
        let dy = origin_y - iy0 as f32;
        let ddx = 1.0 - dx;
        let ddy = 1.0 - dy;
        let w00 = ddx * ddy;
        let w01 = ddx * dy;
        let w10 = dx * ddy;
        let w11 = dx * dy;

        let mut data = [0.0_f32; 16];
        let mut j0 = [0.0_f32; 16];
        let mut j1 = [0.0_f32; 16];
        let mut sum = 0.0_f32;
        let mut gs0 = 0.0_f32;
        let mut gs1 = 0.0_f32;
        let base_x = ix0 - 1;
        for (r, &ry) in rel_offsets.iter().enumerate() {
            let y = iy0 + ry;
            let rm1 = &image.row(y - 1)[base_x..base_x + row_len];
            let r0 = &image.row(y)[base_x..base_x + row_len];
            let rp1 = &image.row(y + 1)[base_x..base_x + row_len];
            let rp2 = &image.row(y + 2)[base_x..base_x + row_len];
            for (c, &rx) in rel_offsets.iter().enumerate() {
                let x = rx + 1;
                let p01 = f32::from(r0[x - 1]);
                let p11 = f32::from(r0[x]);
                let p21 = f32::from(r0[x + 1]);
                let p31 = f32::from(r0[x + 2]);
                let p02 = f32::from(rp1[x - 1]);
                let p12 = f32::from(rp1[x]);
                let p22 = f32::from(rp1[x + 1]);
                let p32 = f32::from(rp1[x + 2]);
                let p10 = f32::from(rm1[x]);
                let p20 = f32::from(rm1[x + 1]);
                let p13 = f32::from(rp2[x]);
                let p23 = f32::from(rp2[x + 1]);
                let val = w00 * p11 + w01 * p12 + w10 * p21 + w11 * p22;
                let right = w00 * p21 + w01 * p22 + w10 * p31 + w11 * p32;
                let left = w00 * p01 + w01 * p02 + w10 * p11 + w11 * p12;
                let down = w00 * p12 + w01 * p13 + w10 * p22 + w11 * p23;
                let up = w00 * p10 + w01 * p11 + w10 * p20 + w11 * p21;
                let gx = 0.5 * (right - left);
                let gy = 0.5 * (down - up);
                let k = r * 4 + c;
                data[k] = val;
                j0[k] = gx;
                j1[k] = gy;
                sum += val;
                gs0 += gx;
                gs1 += gy;
            }
        }
        if sum <= f32::EPSILON * 16.0 || !sum.is_finite() {
            return Self {
                inv_j0: [0.0; 16],
                inv_j1: [0.0; 16],
                h_inv_jt_data: [0.0; 2],
                wide,
                valid: false,
            };
        }
        let inv_sum = 1.0 / sum;
        let mean_inv = 16.0 * inv_sum;
        let gs0_s = gs0 * inv_sum;
        let gs1_s = gs1 * inv_sum;
        let mut h00 = 0.0_f32;
        let mut h01 = 0.0_f32;
        let mut h11 = 0.0_f32;
        for k in 0..16 {
            let d = data[k];
            let a = (j0[k] - gs0_s * d) * mean_inv;
            let b = (j1[k] - gs1_s * d) * mean_inv;
            j0[k] = a;
            j1[k] = b;
            data[k] = d * mean_inv;
            h00 += a * a;
            h01 += a * b;
            h11 += b * b;
        }
        let det = h00 * h11 - h01 * h01;
        if !(det.is_finite() && det > 1e-12) {
            return Self {
                inv_j0: [0.0; 16],
                inv_j1: [0.0; 16],
                h_inv_jt_data: [0.0; 2],
                wide,
                valid: false,
            };
        }
        let inv_det = 1.0 / det;
        let ih00 = h11 * inv_det;
        let ih01 = -h01 * inv_det;
        let ih11 = h00 * inv_det;
        let mut inv_j0 = [0.0_f32; 16];
        let mut inv_j1 = [0.0_f32; 16];
        let mut hd0 = 0.0_f32;
        let mut hd1 = 0.0_f32;
        for k in 0..16 {
            let r0 = ih00 * j0[k] + ih01 * j1[k];
            let r1 = ih01 * j0[k] + ih11 * j1[k];
            inv_j0[k] = r0;
            inv_j1[k] = r1;
            hd0 += r0 * data[k];
            hd1 += r1 * data[k];
        }
        Self {
            inv_j0,
            inv_j1,
            h_inv_jt_data: [hd0, hd1],
            wide,
            valid: hd0.is_finite() && hd1.is_finite(),
        }
    }

    #[inline]
    #[must_use]
    pub(crate) fn track(
        &self,
        image: &Image<'_, u16>,
        translation: &mut Vector2<f32>,
        max_iterations: i32,
        tol_sq: f32,
    ) -> bool {
        let max_x = image.w as f32 - 3.0;
        let max_y = image.h as f32 - 3.0;
        let span = if self.wide { 5.0_f32 } else { 3.0_f32 };
        let rel_offsets: [usize; 4] = if self.wide {
            [0, 3, 7, 10]
        } else {
            [0, 2, 4, 6]
        };
        let row_len = if self.wide { 12 } else { 8 };
        let min_pos = 2.0 + span;
        let inner_max_x = max_x - span;
        let inner_max_y = max_y - span;
        let mut tx = translation.x;
        let mut ty = translation.y;
        for _ in 0..max_iterations {
            if !(tx >= min_pos && tx < inner_max_x && ty >= min_pos && ty < inner_max_y) {
                return false;
            }
            let origin_x = tx - span;
            let origin_y = ty - span;
            let ix0 = origin_x as usize;
            let iy0 = origin_y as usize;
            let dx = origin_x - ix0 as f32;
            let dy = origin_y - iy0 as f32;
            let ddx = 1.0 - dx;
            let ddy = 1.0 - dy;
            let w00 = ddx * ddy;
            let w01 = ddx * dy;
            let w10 = dx * ddy;
            let w11 = dx * dy;

            let mut sum = 0.0_f32;
            let mut acc0 = 0.0_f32;
            let mut acc1 = 0.0_f32;
            for (r, &ry) in rel_offsets.iter().enumerate() {
                let y = iy0 + ry;
                let row0 = &image.row(y)[ix0..ix0 + row_len];
                let row1 = &image.row(y + 1)[ix0..ix0 + row_len];
                let k0 = r * 4;
                for (c, &rx) in rel_offsets.iter().enumerate() {
                    let v = w00 * f32::from(row0[rx])
                        + w01 * f32::from(row1[rx])
                        + w10 * f32::from(row0[rx + 1])
                        + w11 * f32::from(row1[rx + 1]);
                    sum += v;
                    acc0 += self.inv_j0[k0 + c] * v;
                    acc1 += self.inv_j1[k0 + c] * v;
                }
            }
            if sum <= f32::EPSILON || !sum.is_finite() {
                return false;
            }
            let scale = 16.0 / sum;
            let inc_x = self.h_inv_jt_data[0] - scale * acc0;
            let inc_y = self.h_inv_jt_data[1] - scale * acc1;
            if !(inc_x.is_finite() && inc_y.is_finite() && inc_x.abs() < 1e6 && inc_y.abs() < 1e6) {
                return false;
            }
            tx += inc_x;
            ty += inc_y;
            if !(2.0 <= tx && tx < max_x && 2.0 <= ty && ty < max_y) {
                return false;
            }
            if inc_x * inc_x + inc_y * inc_y < tol_sq {
                break;
            }
        }
        translation.x = tx;
        translation.y = ty;
        true
    }
}

/// Stack-resident 16×16 `f32` image tile cached across Gauss-Newton iterations
/// at a single pyramid level. Padded to 273 elements so `((iy & 15) << 4) + (ix & 15) + 17`
/// is statically in bounds with zero panic branches.
pub(crate) struct PatchTile {
    data: [f32; 273],
    x0: i32,
    y0: i32,
    valid: bool,
}

impl PatchTile {
    #[inline]
    pub(crate) const fn new() -> Self {
        Self {
            data: [0.0; 273],
            x0: 0,
            y0: 0,
            valid: false,
        }
    }

    #[inline]
    fn ensure_loaded(
        &mut self,
        image: &Image<'_, u16>,
        tx: f32,
        ty: f32,
        rx: f32,
        ry: f32,
    ) -> bool {
        if self.valid {
            let x0f = self.x0 as f32;
            let y0f = self.y0 as f32;
            if tx - rx >= x0f && tx + rx < x0f + 14.99 && ty - ry >= y0f && ty + ry < y0f + 14.99 {
                return true;
            }
        }
        let x0 = tx.floor() as i32 - 7;
        let y0 = ty.floor() as i32 - 7;
        if x0 < 0 || y0 < 0 || (x0 as usize) + 16 > image.w || (y0 as usize) + 16 > image.h {
            return false;
        }
        let ux0 = x0 as usize;
        let uy0 = y0 as usize;
        for r in 0..16 {
            let src = &image.row(uy0 + r)[ux0..ux0 + 16];
            let dst = &mut self.data[r * 16..r * 16 + 16];
            for c in 0..16 {
                dst[c] = f32::from(src[c]);
            }
        }
        self.x0 = x0;
        self.y0 = y0;
        self.valid = true;
        true
    }
}

/// Scalar-specific reduction used by the pinned Eigen implementation.
pub trait PatchScalar: ImageScalar {
    fn product_sum3(a: Self, b: Self, c: Self) -> Self;
}
impl PatchScalar for f32 {
    fn product_sum3(a: Self, b: Self, c: Self) -> Self {
        a + (b + c)
    }
}
impl PatchScalar for f64 {
    fn product_sum3(a: Self, b: Self, c: Self) -> Self {
        (a + b) + c
    }
}
use firefly_camera_models::image::image::Image;
use firefly_camera_models::image::image::ImageScalar;
use firefly_camera_models::image::image::Pixel;
use nalgebra::{Isometry2, Matrix3, Point2, SMatrix, SVector, Vector2, Vector3};
use std::marker::PhantomData;

/// Eigen's coefficient product uses a balanced scalar reduction for the fixed
/// 24/52-sample, strided patch rows. A sequential dot changes tracker updates.
#[inline]
pub(super) fn patch_increment<const N: usize>(
    inverse_jacobian: &SMatrix<f32, 3, N>,
    residual: &SVector<f32, N>,
) -> Vector3<f32> {
    #[inline]
    fn sum3(inv: &[f32], res: &[f32]) -> [f32; 3] {
        let (r0, r1, r2) = (res[0], res[1], res[2]);
        [
            -inv[0] * r0 + (-inv[3] * r1 + -inv[6] * r2),
            -inv[1] * r0 + (-inv[4] * r1 + -inv[7] * r2),
            -inv[2] * r0 + (-inv[5] * r1 + -inv[8] * r2),
        ]
    }
    #[inline]
    fn sum4(inv: &[f32], res: &[f32]) -> [f32; 3] {
        let (r0, r1, r2, r3) = (res[0], res[1], res[2], res[3]);
        [
            (-inv[0] * r0 + -inv[3] * r1) + (-inv[6] * r2 + -inv[9] * r3),
            (-inv[1] * r0 + -inv[4] * r1) + (-inv[7] * r2 + -inv[10] * r3),
            (-inv[2] * r0 + -inv[5] * r1) + (-inv[8] * r2 + -inv[11] * r3),
        ]
    }
    #[inline]
    fn add3(a: [f32; 3], b: [f32; 3]) -> [f32; 3] {
        [a[0] + b[0], a[1] + b[1], a[2] + b[2]]
    }
    #[inline]
    fn sum6(inv: &[f32], res: &[f32]) -> [f32; 3] {
        add3(sum3(&inv[..9], &res[..3]), sum3(&inv[9..18], &res[3..6]))
    }
    #[inline]
    fn sum13(inv: &[f32], res: &[f32]) -> [f32; 3] {
        let lo = sum6(&inv[..18], &res[..6]);
        let hi = add3(
            sum3(&inv[18..27], &res[6..9]),
            sum4(&inv[27..39], &res[9..13]),
        );
        add3(lo, hi)
    }
    fn reduce_generic(inv: &[f32], res: &[f32]) -> [f32; 3] {
        match res.len() {
            1 => {
                let r = res[0];
                [-inv[0] * r, -inv[1] * r, -inv[2] * r]
            }
            2 => {
                let (r0, r1) = (res[0], res[1]);
                [
                    -inv[0] * r0 + -inv[3] * r1,
                    -inv[1] * r0 + -inv[4] * r1,
                    -inv[2] * r0 + -inv[5] * r1,
                ]
            }
            3 => sum3(inv, res),
            4 => sum4(inv, res),
            n => {
                let half = n / 2;
                add3(
                    reduce_generic(&inv[..3 * half], &res[..half]),
                    reduce_generic(&inv[3 * half..], &res[half..]),
                )
            }
        }
    }
    assert!(N > 0, "optical-flow patterns contain samples");
    let inv = inverse_jacobian.as_slice();
    let res = residual.as_slice();
    let total = match N {
        52 => {
            let q0 = sum13(&inv[0..39], &res[0..13]);
            let q1 = sum13(&inv[39..78], &res[13..26]);
            let q2 = sum13(&inv[78..117], &res[26..39]);
            let q3 = sum13(&inv[117..156], &res[39..52]);
            add3(add3(q0, q1), add3(q2, q3))
        }
        24 => {
            let q0 = sum6(&inv[0..18], &res[0..6]);
            let q1 = sum6(&inv[18..36], &res[6..12]);
            let q2 = sum6(&inv[36..54], &res[12..18]);
            let q3 = sum6(&inv[54..72], &res[18..24]);
            add3(add3(q0, q1), add3(q2, q3))
        }
        _ => reduce_generic(inv, res),
    };
    Vector3::from(total)
}

/// Image operations used by the upstream templated patch helpers.
pub trait PatchImage<S: ImageScalar> {
    fn in_bounds(&self, position: &Vector2<S>, border: S) -> bool;
    fn interp(&self, position: &Vector2<S>) -> S;
    fn interp_grad(&self, position: &Vector2<S>) -> Vector3<S>;
}
impl<S: ImageScalar, T: Pixel> PatchImage<S> for Image<'_, T> {
    fn in_bounds(&self, p: &Vector2<S>, border: S) -> bool {
        self.in_bounds(p, border)
    }
    fn interp(&self, p: &Vector2<S>) -> S {
        self.interp(p)
    }
    fn interp_grad(&self, p: &Vector2<S>) -> Vector3<S> {
        self.interp_grad(p)
    }
}

/// Mean-normalized inverse-compositional SE(2) optical-flow patch.
#[derive(Clone)]
pub struct OpticalFlowPatch<S: PatchScalar, P: Pattern<S, N>, const N: usize> {
    pub pos: Vector2<S>,
    /// Negative entries denote samples outside the source image.
    pub data: SVector<S, N>,
    pub h_se2_inv_j_se2_t: SMatrix<S, 3, N>,
    /// Precomputed `h_se2_inv_j_se2_t * data` for single-pass fused LK updates.
    h_inv_jt_data: Vector3<S>,
    pub mean: S,
    pub valid: bool,
    all_valid: bool,
    pattern: PhantomData<fn() -> P>,
}

impl<S: PatchScalar, P: Pattern<S, N>, const N: usize> Default for OpticalFlowPatch<S, P, N> {
    fn default() -> Self {
        Self {
            pos: Vector2::zeros(),
            data: SVector::zeros(),
            h_se2_inv_j_se2_t: SMatrix::zeros(),
            h_inv_jt_data: Vector3::zeros(),
            mean: S::zero(),
            valid: false,
            all_valid: false,
            pattern: PhantomData,
        }
    }
}

impl<S: PatchScalar, P: Pattern<S, N>, const N: usize> OpticalFlowPatch<S, P, N> {
    #[must_use]
    pub fn new(image: &Image<'_, u16>, pos: &Vector2<S>) -> Self {
        let mut patch = Self::default();
        patch.set_from_image(image, pos);
        patch
    }

    pub fn set_data(
        image: &impl PatchImage<S>,
        pos: &Vector2<S>,
        mean: &mut S,
        data: &mut SVector<S, N>,
        se2: Option<&Isometry2<S>>,
    ) {
        let pattern = P::pattern2();
        let mut count = S::zero();
        let mut sum = S::zero();
        for i in 0..N {
            let offset = pattern.column(i).into_owned();
            let p = *pos + se2.map_or(offset, |t| t.transform_point(&Point2::from(offset)).coords);
            if image.in_bounds(&p, S::one() + S::one()) {
                data[i] = image.interp(&p);
                sum += data[i];
                count += S::one();
            } else {
                data[i] = -S::one();
            }
        }
        *mean = sum / count;
        // Upstream normalizes invalid entries too; preserve NaN/Inf for empty/black patches.
        *data /= *mean;
    }

    pub fn set_data_jac_se2(
        image: &impl PatchImage<S>,
        pos: &Vector2<S>,
        mean: &mut S,
        data: &mut SVector<S, N>,
        jacobian: &mut SMatrix<S, N, 3>,
    ) {
        let pattern = P::pattern2();
        let mut count = S::zero();
        let mut sum = S::zero();
        let mut grad_sum = Vector3::<S>::zeros();
        for i in 0..N {
            let p = *pos + pattern.column(i);
            if image.in_bounds(&p, S::one() + S::one()) {
                let g = image.interp_grad(&p);
                data[i] = g[0];
                sum += g[0];
                jacobian[(i, 0)] = g[1];
                jacobian[(i, 1)] = g[2];
                jacobian[(i, 2)] = -g[1] * pattern[(1, i)] + g[2] * pattern[(0, i)];
                grad_sum += jacobian.row(i).transpose();
                count += S::one();
            } else {
                data[i] = -S::one();
            }
        }
        *mean = sum / count;
        let mean_inv = count / sum;
        for i in 0..N {
            if data[i] >= S::zero() {
                for j in 0..3 {
                    jacobian[(i, j)] -= grad_sum[j] * data[i] / sum;
                }
                data[i] *= mean_inv;
            } else {
                jacobian.row_mut(i).fill(S::zero());
            }
        }
        *jacobian *= mean_inv;
    }

    #[expect(
        clippy::too_many_lines,
        reason = "Dispatches dense 8x8 tiled, interior, and border patch builders"
    )]
    pub fn set_from_image(&mut self, image: &Image<'_, u16>, pos: &Vector2<S>) {
        self.pos = *pos;
        let pattern = P::pattern2();
        let two = S::one() + S::one();
        let three = two + S::one();
        let max_x = S::from_usize_fast(image.w) - three;
        let max_y = S::from_usize_fast(image.h) - three;
        let max_radius = S::from_f64_fast(P::max_coord());
        let interior = pos.x >= two + max_radius
            && pos.x < max_x - max_radius
            && pos.y >= two + max_radius
            && pos.y < max_y - max_radius;

        let mut j0 = [S::zero(); N];
        let mut j1 = [S::zero(); N];
        let mut j2 = [S::zero(); N];
        let data = self.data.as_mut_slice();
        let pat = pattern.as_slice();

        let mut count_int = 0_usize;
        let mut sum = S::zero();
        let mut gs0 = S::zero();
        let mut gs1 = S::zero();
        let mut gs2 = S::zero();

        if interior && P::is_dense_8x8_half() && N == 52 {
            // Pattern51 offsets are all half-integers {-3.5..+3.5} on a dense 8×8 grid,
            // so all 52 points share identical bilinear weights (w00..w11) and central
            // differences reuse a single 10×10 interpolated tile (5.2× fewer loads).
            count_int = N;
            let origin_x = pos.x - max_radius;
            let origin_y = pos.y - max_radius;
            let ix0 = origin_x.to_usize_trunc();
            let iy0 = origin_y.to_usize_trunc();
            let dx = origin_x - S::from_usize_fast(ix0);
            let dy = origin_y - S::from_usize_fast(iy0);
            let ddx = S::one() - dx;
            let ddy = S::one() - dy;
            let w00 = ddx * ddy;
            let w01 = ddx * dy;
            let w10 = dx * ddy;
            let w11 = dx * dy;
            let mut tile = [S::zero(); 100];
            let base_x = ix0 - 1;
            let base_y = iy0 - 1;
            for r in 0..10 {
                let row0 = &image.row(base_y + r)[base_x..base_x + 11];
                let row1 = &image.row(base_y + r + 1)[base_x..base_x + 11];
                let dst = &mut tile[r * 10..r * 10 + 10];
                for c in 0..10 {
                    let p00 = S::from_u16_fast(row0[c]);
                    let p01 = S::from_u16_fast(row1[c]);
                    let p10 = S::from_u16_fast(row0[c + 1]);
                    let p11 = S::from_u16_fast(row1[c + 1]);
                    dst[c] = w00 * p00 + w01 * p01 + w10 * p10 + w11 * p11;
                }
            }
            let half = S::half();
            for i in 0..N {
                let idx = DENSE_8X8_IDX10[i];
                let val = tile[idx];
                let gx = half * (tile[idx + 1] - tile[idx - 1]);
                let gy = half * (tile[idx + 10] - tile[idx - 10]);
                let ox = pat[2 * i];
                let oy = pat[2 * i + 1];
                let gth = -gx * oy + gy * ox;
                data[i] = val;
                sum += val;
                j0[i] = gx;
                j1[i] = gy;
                j2[i] = gth;
                gs0 += gx;
                gs1 += gy;
                gs2 += gth;
            }
        } else if interior && P::is_pattern50() && N == 52 {
            // Pattern50 offsets span 1.5-px steps with only 2 fractional phases per axis
            // (4 weight sets total). Load the 15×15 raw block once into a 16-stride tile.
            count_int = N;
            let origin_x = pos.x - max_radius;
            let origin_y = pos.y - max_radius;
            let ix0 = origin_x.to_usize_trunc();
            let iy0 = origin_y.to_usize_trunc();
            let dx0 = origin_x - S::from_usize_fast(ix0);
            let dy0 = origin_y - S::from_usize_fast(iy0);
            let half = S::half();
            let (carry_x, dx1) = if dx0 >= half {
                (1_usize, dx0 - half)
            } else {
                (0_usize, dx0 + half)
            };
            let (carry_y, dy1) = if dy0 >= half {
                (1_usize, dy0 - half)
            } else {
                (0_usize, dy0 + half)
            };
            let dxs = [dx0, dx1];
            let dys = [dy0, dy1];
            let mut weights = [[S::zero(); 4]; 4];
            for py in 0..2 {
                let dy = dys[py];
                let ddy = S::one() - dy;
                for px in 0..2 {
                    let dx = dxs[px];
                    let ddx = S::one() - dx;
                    weights[(py << 1) | px] = [ddx * ddy, ddx * dy, dx * ddy, dx * dy];
                }
            }
            let mut tile = [S::zero(); 308];
            let base_x = ix0 - 1;
            let base_y = iy0 - 1;
            for r in 0..15 {
                let src = &image.row(base_y + r)[base_x..base_x + 15];
                let dst = &mut tile[r * 16..r * 16 + 15];
                for c in 0..15 {
                    dst[c] = S::from_u16_fast(src[c]);
                }
            }
            for i in 0..N {
                let (bx, px, by, py) = PATTERN50_META[i];
                let tx = usize::from(bx) + usize::from(px) * carry_x;
                let ty = usize::from(by) + usize::from(py) * carry_y;
                let [w00, w01, w10, w11] = weights[(usize::from(py) << 1) | usize::from(px)];
                let base = ((ty & 15) << 4) + (tx & 15);
                let p10 = tile[base + 1];
                let p20 = tile[base + 2];
                let p01 = tile[base + 16];
                let p11 = tile[base + 17];
                let p21 = tile[base + 18];
                let p31 = tile[base + 19];
                let p02 = tile[base + 32];
                let p12 = tile[base + 33];
                let p22 = tile[base + 34];
                let p32 = tile[base + 35];
                let p13 = tile[base + 49];
                let p23 = tile[base + 50];
                let val = w00 * p11 + w01 * p12 + w10 * p21 + w11 * p22;
                let right = w00 * p21 + w01 * p22 + w10 * p31 + w11 * p32;
                let left = w00 * p01 + w01 * p02 + w10 * p11 + w11 * p12;
                let down = w00 * p12 + w01 * p13 + w10 * p22 + w11 * p23;
                let up = w00 * p10 + w01 * p11 + w10 * p20 + w11 * p21;
                let gx = half * (right - left);
                let gy = half * (down - up);
                let ox = pat[2 * i];
                let oy = pat[2 * i + 1];
                let gth = -gx * oy + gy * ox;
                data[i] = val;
                sum += val;
                j0[i] = gx;
                j1[i] = gy;
                j2[i] = gth;
                gs0 += gx;
                gs1 += gy;
                gs2 += gth;
            }
        } else if interior {
            count_int = N;
            for i in 0..N {
                let ox = pat[2 * i];
                let oy = pat[2 * i + 1];
                let g = image.interp_grad_u16(pos.x + ox, pos.y + oy);
                data[i] = g[0];
                sum += g[0];
                let gx = g[1];
                let gy = g[2];
                let gth = -gx * oy + gy * ox;
                j0[i] = gx;
                j1[i] = gy;
                j2[i] = gth;
                gs0 += gx;
                gs1 += gy;
                gs2 += gth;
            }
        } else {
            for i in 0..N {
                let ox = pat[2 * i];
                let oy = pat[2 * i + 1];
                let px = pos.x + ox;
                let py = pos.y + oy;
                if two <= px && px < max_x && two <= py && py < max_y {
                    let g = image.interp_grad_u16(px, py);
                    data[i] = g[0];
                    sum += g[0];
                    let gx = g[1];
                    let gy = g[2];
                    let gth = -gx * oy + gy * ox;
                    j0[i] = gx;
                    j1[i] = gy;
                    j2[i] = gth;
                    gs0 += gx;
                    gs1 += gy;
                    gs2 += gth;
                    count_int += 1;
                } else {
                    data[i] = -S::one();
                }
            }
        }

        self.all_valid = count_int == N;
        let count = S::from_usize_fast(count_int);
        self.mean = sum / count;
        let mean_inv = count / sum;

        if self.all_valid {
            for i in 0..N {
                let d = data[i];
                j0[i] = (j0[i] - gs0 * d / sum) * mean_inv;
                j1[i] = (j1[i] - gs1 * d / sum) * mean_inv;
                j2[i] = (j2[i] - gs2 * d / sum) * mean_inv;
                data[i] = d * mean_inv;
            }
        } else {
            for i in 0..N {
                let d = data[i];
                if d >= S::zero() {
                    j0[i] = (j0[i] - gs0 * d / sum) * mean_inv;
                    j1[i] = (j1[i] - gs1 * d / sum) * mean_inv;
                    j2[i] = (j2[i] - gs2 * d / sum) * mean_inv;
                    data[i] = d * mean_inv;
                } else {
                    j0[i] = S::zero() * mean_inv;
                    j1[i] = S::zero() * mean_inv;
                    j2[i] = S::zero() * mean_inv;
                }
            }
        }

        let mut h00 = S::zero();
        let mut h01 = S::zero();
        let mut h02 = S::zero();
        let mut h11 = S::zero();
        let mut h12 = S::zero();
        let mut h22 = S::zero();
        for i in 0..N {
            let a = j0[i];
            let b = j1[i];
            let c = j2[i];
            h00 += a * a;
            h01 += a * b;
            h02 += a * c;
            h11 += b * b;
            h12 += b * c;
            h22 += c * c;
        }
        let h = Matrix3::new(h00, h01, h02, h01, h11, h12, h02, h12, h22);
        let h_inv = ldlt_inverse(h);
        // Eigen's packetized double and unrolled float products have different
        // reduction orders; nearly singular patches amplify reassociation.
        let out = self.h_se2_inv_j_se2_t.as_mut_slice();
        let mut hd0 = S::zero();
        let mut hd1 = S::zero();
        let mut hd2 = S::zero();
        for c in 0..N {
            let a = j0[c];
            let b = j1[c];
            let d = j2[c];
            let r0 = S::product_sum3(h_inv[(0, 0)] * a, h_inv[(0, 1)] * b, h_inv[(0, 2)] * d);
            let r1 = S::product_sum3(h_inv[(1, 0)] * a, h_inv[(1, 1)] * b, h_inv[(1, 2)] * d);
            let r2 = S::product_sum3(h_inv[(2, 0)] * a, h_inv[(2, 1)] * b, h_inv[(2, 2)] * d);
            out[3 * c] = r0;
            out[3 * c + 1] = r1;
            out[3 * c + 2] = r2;
            let dc = data[c];
            hd0 += r0 * dc;
            hd1 += r1 * dc;
            hd2 += r2 * dc;
        }
        self.h_inv_jt_data = Vector3::new(hd0, hd1, hd2);
        self.valid = self.mean > S::default_epsilon()
            && self
                .h_se2_inv_j_se2_t
                .iter()
                .all(nalgebra::ComplexField::is_finite)
            && self.data.iter().all(nalgebra::ComplexField::is_finite);
    }

    #[must_use]
    pub fn residual(
        &self,
        image: &Image<'_, u16>,
        transformed_pattern: &SMatrix<S, 2, N>,
        residual: &mut SVector<S, N>,
    ) -> bool {
        let two = S::one() + S::one();
        let three = two + S::one();
        let max_x = S::from_usize_fast(image.w) - three;
        let max_y = S::from_usize_fast(image.h) - three;
        let tp = transformed_pattern.as_slice();
        let res = residual.as_mut_slice();

        let mut sum = S::zero();
        let mut count_int = 0_usize;
        for i in 0..N {
            let px = tp[2 * i];
            let py = tp[2 * i + 1];
            if two <= px && px < max_x && two <= py && py < max_y {
                let v = image.interp_u16(px, py);
                res[i] = v;
                sum += v;
                count_int += 1;
            } else {
                res[i] = -S::one();
            }
        }
        if sum < S::default_epsilon() {
            res.fill(S::zero());
            return false;
        }
        let scale = S::from_usize_fast(count_int) / sum;
        let data = self.data.as_slice();
        if self.all_valid && count_int == N {
            for (r, &d) in res.iter_mut().zip(data) {
                *r = *r * scale - d;
            }
            return N > N / 2;
        }
        let mut num_residuals = 0;
        for (r, &d) in res.iter_mut().zip(data) {
            if *r >= S::zero() && d >= S::zero() {
                *r = *r * scale - d;
                num_residuals += 1;
            } else {
                *r = S::zero();
            }
        }
        num_residuals > N / 2
    }

    /// Fused affine pattern transform + residual evaluation with an interior
    /// bounding-box fast path that eliminates per-sample bounds checks.
    #[inline]
    #[must_use]
    #[expect(
        clippy::too_many_arguments,
        reason = "Fuses affine transform components directly into residual sampling"
    )]
    pub(crate) fn residual_affine(
        &self,
        image: &Image<'_, u16>,
        pattern: &[S],
        m00: S,
        m01: S,
        m10: S,
        m11: S,
        tx: S,
        ty: S,
        residual: &mut SVector<S, N>,
    ) -> bool {
        let two = S::one() + S::one();
        let three = two + S::one();
        let max_x = S::from_usize_fast(image.w) - three;
        let max_y = S::from_usize_fast(image.h) - three;
        let max_r = S::from_f64_fast(7.0);
        let rx = (m00.abs() + m01.abs()) * max_r;
        let ry = (m10.abs() + m11.abs()) * max_r;
        let interior = tx >= two + rx && tx < max_x - rx && ty >= two + ry && ty < max_y - ry;

        let res = residual.as_mut_slice();
        let data = self.data.as_slice();

        if interior && self.all_valid {
            let mut sum = S::zero();
            for (i, dst) in res.iter_mut().enumerate() {
                let ox = pattern[2 * i];
                let oy = pattern[2 * i + 1];
                let px = m00 * ox + m01 * oy + tx;
                let py = m10 * ox + m11 * oy + ty;
                let v = image.interp_u16(px, py);
                *dst = v;
                sum += v;
            }
            if sum < S::default_epsilon() {
                res.fill(S::zero());
                return false;
            }
            let scale = S::from_usize_fast(N) / sum;
            for (r, &d) in res.iter_mut().zip(data) {
                *r = *r * scale - d;
            }
            return N > N / 2;
        }

        let mut sum = S::zero();
        let mut count_int = 0_usize;
        for (i, dst) in res.iter_mut().enumerate() {
            let ox = pattern[2 * i];
            let oy = pattern[2 * i + 1];
            let px = m00 * ox + m01 * oy + tx;
            let py = m10 * ox + m11 * oy + ty;
            if two <= px && px < max_x && two <= py && py < max_y {
                let v = image.interp_u16(px, py);
                *dst = v;
                sum += v;
                count_int += 1;
            } else {
                *dst = -S::one();
            }
        }
        if sum < S::default_epsilon() {
            res.fill(S::zero());
            return false;
        }
        let scale = S::from_usize_fast(count_int) / sum;
        let mut num_residuals = 0;
        for (r, &d) in res.iter_mut().zip(data) {
            if *r >= S::zero() && d >= S::zero() {
                *r = *r * scale - d;
                num_residuals += 1;
            } else {
                *r = S::zero();
            }
        }
        num_residuals > N / 2
    }
}

impl<P: Pattern<f32, N>, const N: usize> OpticalFlowPatch<f32, P, N> {
    /// Single-pass fused affine sampling and Gauss-Newton SE(2) increment:
    /// `Δξ = H⁻¹Jᵀ d − (N / sum) · H⁻¹Jᵀ v`.
    #[inline]
    #[must_use]
    #[expect(
        clippy::too_many_arguments,
        clippy::too_many_lines,
        reason = "Fuses affine transform, tiled sampling, and increment reduction into one pass"
    )]
    pub(crate) fn fused_increment_affine(
        &self,
        image: &Image<'_, u16>,
        pattern: &[f32],
        tile: &mut PatchTile,
        m00: f32,
        m01: f32,
        m10: f32,
        m11: f32,
        tx: f32,
        ty: f32,
    ) -> Option<Vector3<f32>> {
        let max_x = image.w as f32 - 3.0;
        let max_y = image.h as f32 - 3.0;
        let max_r = P::max_coord() as f32;
        let rx = (m00.abs() + m01.abs()) * max_r;
        let ry = (m10.abs() + m11.abs()) * max_r;
        if self.all_valid && tx >= 2.0 + rx && tx < max_x - rx && ty >= 2.0 + ry && ty < max_y - ry
        {
            let inv = self.h_se2_inv_j_se2_t.as_slice();
            let mut sum = 0.0_f32;
            let mut acc0 = 0.0_f32;
            let mut acc1 = 0.0_f32;
            let mut acc2 = 0.0_f32;

            if P::is_dense_8x8_half()
                && N == 52
                && m00 == 1.0
                && m01 == 0.0
                && m10 == 0.0
                && m11 == 1.0
            {
                // Unrotated Pattern51 (iteration 0 of every pyramid level):
                // all 52 points share one bilinear weight set on a contiguous 8×8 grid.
                let origin_x = tx - max_r;
                let origin_y = ty - max_r;
                let ix0 = origin_x as usize;
                let iy0 = origin_y as usize;
                let dx = origin_x - ix0 as f32;
                let dy = origin_y - iy0 as f32;
                let ddx = 1.0 - dx;
                let ddy = 1.0 - dy;
                let w00 = ddx * ddy;
                let w01 = ddx * dy;
                let w10 = dx * ddy;
                let w11 = dx * dy;
                let mut grid = [0.0_f32; 64];
                for r in 0..8 {
                    let row0 = &image.row(iy0 + r)[ix0..ix0 + 9];
                    let row1 = &image.row(iy0 + r + 1)[ix0..ix0 + 9];
                    let dst = &mut grid[r * 8..r * 8 + 8];
                    for c in 0..8 {
                        dst[c] = w00 * f32::from(row0[c])
                            + w01 * f32::from(row1[c])
                            + w10 * f32::from(row0[c + 1])
                            + w11 * f32::from(row1[c + 1]);
                    }
                }
                for i in 0..52 {
                    let v = grid[DENSE_8X8_IDX8[i]];
                    sum += v;
                    let j = 3 * i;
                    acc0 += inv[j] * v;
                    acc1 += inv[j + 1] * v;
                    acc2 += inv[j + 2] * v;
                }
            } else if P::is_pattern50()
                && N == 52
                && m00 == 1.0
                && m01 == 0.0
                && m10 == 0.0
                && m11 == 1.0
            {
                let origin_x = tx - max_r;
                let origin_y = ty - max_r;
                let ix0 = origin_x as usize;
                let iy0 = origin_y as usize;
                let dx0 = origin_x - ix0 as f32;
                let dy0 = origin_y - iy0 as f32;
                let (carry_x, dx1) = if dx0 >= 0.5 {
                    (1_usize, dx0 - 0.5)
                } else {
                    (0_usize, dx0 + 0.5)
                };
                let (carry_y, dy1) = if dy0 >= 0.5 {
                    (1_usize, dy0 - 0.5)
                } else {
                    (0_usize, dy0 + 0.5)
                };
                let dxs = [dx0, dx1];
                let dys = [dy0, dy1];
                let mut weights = [[0.0_f32; 4]; 4];
                for py in 0..2 {
                    let dy = dys[py];
                    let ddy = 1.0 - dy;
                    for px in 0..2 {
                        let dx = dxs[px];
                        let ddx = 1.0 - dx;
                        weights[(py << 1) | px] = [ddx * ddy, ddx * dy, dx * ddy, dx * dy];
                    }
                }
                let mut raw = [0.0_f32; 273];
                for r in 0..13 {
                    let src = &image.row(iy0 + r)[ix0..ix0 + 13];
                    let dst = &mut raw[r * 16..r * 16 + 13];
                    for c in 0..13 {
                        dst[c] = f32::from(src[c]);
                    }
                }
                for (i, &(bx, px, by, py)) in PATTERN50_META.iter().enumerate() {
                    let lx = usize::from(bx) + usize::from(px) * carry_x;
                    let ly = usize::from(by) + usize::from(py) * carry_y;
                    let [w00, w01, w10, w11] = weights[(usize::from(py) << 1) | usize::from(px)];
                    let base = ((ly & 15) << 4) + (lx & 15);
                    let v = w00 * raw[base]
                        + w01 * raw[base + 16]
                        + w10 * raw[base + 1]
                        + w11 * raw[base + 17];
                    sum += v;
                    let j = 3 * i;
                    acc0 += inv[j] * v;
                    acc1 += inv[j + 1] * v;
                    acc2 += inv[j + 2] * v;
                }
            } else if rx <= 6.8 && ry <= 6.8 && tile.ensure_loaded(image, tx, ty, rx, ry) {
                let local_x = tx - tile.x0 as f32;
                let local_y = ty - tile.y0 as f32;
                let t = &tile.data;
                for i in 0..N {
                    let ox = pattern[2 * i];
                    let oy = pattern[2 * i + 1];
                    let px = m00 * ox + m01 * oy + local_x;
                    let py = m10 * ox + m11 * oy + local_y;
                    let ix = px as usize;
                    let iy = py as usize;
                    let dx = px - ix as f32;
                    let dy = py - iy as f32;
                    let ddx = 1.0 - dx;
                    let ddy = 1.0 - dy;
                    let base = ((iy & 15) << 4) + (ix & 15);
                    let v = (ddx * ddy) * t[base]
                        + (ddx * dy) * t[base + 16]
                        + (dx * ddy) * t[base + 1]
                        + (dx * dy) * t[base + 17];
                    sum += v;
                    let j = 3 * i;
                    acc0 += inv[j] * v;
                    acc1 += inv[j + 1] * v;
                    acc2 += inv[j + 2] * v;
                }
            } else {
                for i in 0..N {
                    let ox = pattern[2 * i];
                    let oy = pattern[2 * i + 1];
                    let px = m00 * ox + m01 * oy + tx;
                    let py = m10 * ox + m11 * oy + ty;
                    let v = image.interp_u16(px, py);
                    sum += v;
                    let j = 3 * i;
                    acc0 += inv[j] * v;
                    acc1 += inv[j + 1] * v;
                    acc2 += inv[j + 2] * v;
                }
            }
            if sum < f32::EPSILON {
                return None;
            }
            let scale = N as f32 / sum;
            return Some(Vector3::new(
                self.h_inv_jt_data.x - scale * acc0,
                self.h_inv_jt_data.y - scale * acc1,
                self.h_inv_jt_data.z - scale * acc2,
            ));
        }

        let mut residual = SVector::<f32, N>::zeros();
        if !self.residual_affine(image, pattern, m00, m01, m10, m11, tx, ty, &mut residual) {
            return None;
        }
        Some(patch_increment(&self.h_se2_inv_j_se2_t, &residual))
    }
}

pub(super) fn ldlt_inverse<S: ImageScalar>(mut a: Matrix3<S>) -> Matrix3<S> {
    let mut swaps = [0, 1, 2];
    for k in 0..3 {
        let mut pivot = k;
        for j in k + 1..3 {
            if a[(j, j)].abs() > a[(pivot, pivot)].abs() {
                pivot = j;
            }
        }
        swaps[k] = pivot;
        if pivot != k {
            for j in 0..k {
                a.swap((k, j), (pivot, j));
            }
            for i in pivot + 1..3 {
                a.swap((i, k), (i, pivot));
            }
            a.swap((k, k), (pivot, pivot));
            for i in k + 1..pivot {
                a.swap((i, k), (pivot, i));
            }
        }
        let mut temp = Vector3::<S>::zeros();
        for j in 0..k {
            temp[j] = a[(j, j)] * a[(k, j)];
        }
        let mut diagonal_update = S::zero();
        for j in 0..k {
            diagonal_update += a[(k, j)] * temp[j];
        }
        a[(k, k)] -= diagonal_update;
        for i in k + 1..3 {
            let mut update = S::zero();
            for j in 0..k {
                update += a[(i, j)] * temp[j];
            }
            a[(i, k)] -= update;
        }
        let d = a[(k, k)];
        let valid = d.abs() > S::zero();
        if k == 0 && !valid {
            swaps = [0, 1, 2];
            break;
        }
        if valid {
            for i in k + 1..3 {
                a[(i, k)] /= d;
            }
        }
    }
    let mut result = Matrix3::<S>::identity();
    for (k, &pivot) in swaps.iter().enumerate() {
        result.swap_rows(k, pivot);
    }
    for i in 0..3 {
        for col in 0..3 {
            let mut update = S::zero();
            for j in 0..i {
                update += a[(i, j)] * result[(j, col)];
            }
            result[(i, col)] -= update;
        }
    }
    for i in 0..3 {
        let d = a[(i, i)];
        if d.abs() > S::min_positive_value() {
            result.row_mut(i).apply(|v| *v /= d);
        } else {
            result.row_mut(i).fill(S::zero());
        }
    }
    for i in (0..3).rev() {
        for col in 0..3 {
            let mut update = S::zero();
            for j in i + 1..3 {
                update += a[(j, i)] * result[(j, col)];
            }
            result[(i, col)] -= update;
        }
    }
    for (k, &pivot) in swaps.iter().enumerate().rev() {
        result.swap_rows(k, pivot);
    }
    result
}

#[cfg(test)]
mod tests {
    use super::*;

    fn check_increment_order<const N: usize>() {
        fn reference(matrix: &[f32], residual: &[f32], row: usize) -> f32 {
            if residual.len() == 1 {
                -matrix[row] * residual[0]
            } else {
                let half = residual.len() / 2;
                reference(&matrix[..3 * half], &residual[..half], row)
                    + reference(&matrix[3 * half..], &residual[half..], row)
            }
        }
        let mut bits = 17_u32;
        let mut scalar = || {
            bits = bits.wrapping_mul(1_664_525).wrapping_add(1_013_904_223);
            f32::from_bits((bits & 0x807f_ffff) | ((100 + bits % 50) << 23))
        };
        for _ in 0..1024 {
            let matrix = SMatrix::<f32, 3, N>::from_fn(|_, _| scalar());
            let residual = SVector::<f32, N>::from_fn(|_, _| scalar());
            let actual = patch_increment(&matrix, &residual);
            for row in 0..3 {
                assert_eq!(
                    actual[row].to_bits(),
                    reference(matrix.as_slice(), residual.as_slice(), row).to_bits()
                );
            }
        }
    }

    #[test]
    fn compiled_reduction_tree_preserves_eigen_order_bit_for_bit() {
        check_increment_order::<1>();
        check_increment_order::<3>();
        check_increment_order::<24>();
        check_increment_order::<52>();
    }
    use crate::optical_flow::patterns::Pattern52;

    // Port of test/src/test_patch.cpp: analytic image avoids testing a numerical
    // image gradient against the derivative of a different interpolant.
    struct SmoothFunction;
    impl PatchImage<f64> for SmoothFunction {
        fn in_bounds(&self, _: &Vector2<f64>, _: f64) -> bool {
            true
        }
        fn interp(&self, p: &Vector2<f64>) -> f64 {
            (p.x / 100.0 + p.y / 20.0).sin()
        }
        fn interp_grad(&self, p: &Vector2<f64>) -> Vector3<f64> {
            let a = p.x / 100.0 + p.y / 20.0;
            Vector3::new(a.sin(), a.cos() / 100.0, a.cos() / 20.0)
        }
    }

    #[test]
    fn patch_se2_jacobian_matches_upstream_smooth_function() {
        type Patch = OpticalFlowPatch<f64, Pattern52, 52>;
        let pos = Vector2::new(231.4, 123.34345);
        let mut data = SVector::zeros();
        let mut jacobian = SMatrix::zeros();
        let mut mean = 0.0;
        Patch::set_data_jac_se2(&SmoothFunction, &pos, &mut mean, &mut data, &mut jacobian);
        let mut data_only = SVector::zeros();
        let mut mean_only = 0.0;
        Patch::set_data(&SmoothFunction, &pos, &mut mean_only, &mut data_only, None);
        assert!((mean - mean_only).abs() < 1e-8);
        assert!((data - data_only).norm() < 1e-8);
        let epsilon = 1e-6;
        for axis in 0..3 {
            let mut plus = SVector::zeros();
            let mut minus = SVector::zeros();
            // Single-axis SE(2) exponentials: pure translations or pure rotation.
            let mut translation = Vector2::zeros();
            let angle = if axis == 2 {
                epsilon
            } else {
                translation[axis] = epsilon;
                0.0
            };
            let transform = Isometry2::new(translation, angle);
            Patch::set_data(
                &SmoothFunction,
                &pos,
                &mut mean_only,
                &mut plus,
                Some(&transform),
            );
            Patch::set_data(
                &SmoothFunction,
                &pos,
                &mut mean_only,
                &mut minus,
                Some(&transform.inverse()),
            );
            let numeric = (plus - minus) / (2.0 * epsilon);
            assert!((numeric - jacobian.column(axis)).amax() < 1e-8);
        }
    }

    #[test]
    fn black_and_constant_patch_semantics() {
        type Patch = OpticalFlowPatch<f64, Pattern52, 52>;
        let pos = Vector2::new(16.0, 16.0);
        let black = vec![0_u16; 32 * 32];
        let black_image = Image::new(&black, 32, 32, 32);
        let black_patch = Patch::new(&black_image, &pos);
        assert!(!black_patch.valid);
        let mut residual = SVector::repeat(1.0);
        let positions =
            <Pattern52 as Pattern<f64, 52>>::pattern2().map_with_location(|row, _, v| v + pos[row]);
        assert!(!black_patch.residual(&black_image, &positions, &mut residual));
        assert_eq!(residual, SVector::<f64, 52>::zeros());
        let constant = vec![10_u16; 32 * 32];
        let constant_image = Image::new(&constant, 32, 32, 32);
        let constant_patch = Patch::new(&constant_image, &pos);
        // Eigen LDLT's zero-diagonal pseudoinverse accepts the zero Hessian.
        assert!(constant_patch.valid);
        assert_eq!(
            constant_patch.h_se2_inv_j_se2_t,
            SMatrix::<f64, 3, 52>::zeros()
        );
        assert!(constant_patch.residual(&constant_image, &positions, &mut residual));
        assert_eq!(residual, SVector::<f64, 52>::zeros());
    }
}
