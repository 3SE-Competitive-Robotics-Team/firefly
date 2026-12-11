use firefly_camera_models::image::image::{Image, ImageMut, ManagedImage};
use std::sync::Arc;

/// Read-only levels used by feature detection and patch tracking.
pub trait PyramidLevels: Sync {
    fn lvl(&self, level: usize) -> Image<'_, u16>;
}

impl PyramidLevels for ManagedImagePyr<u16> {
    fn lvl(&self, level: usize) -> Image<'_, u16> {
        self.lvl(level)
    }
}

/// The original image is shared with the mapping frontend. Reduced levels use one allocation.
pub struct SharedImagePyr {
    base: Arc<ManagedImage<u16>>,
    reduced: ManagedImage<u16>,
}

impl SharedImagePyr {
    #[must_use]
    pub fn new(base: Arc<ManagedImage<u16>>, levels: usize) -> Self {
        let mut reduced = ManagedImage::new(base.w / 2, if levels == 0 { 0 } else { base.h });
        let mut row_buf = vec![0_i32; base.w];
        for level in 1..=levels {
            let last = level - 1;
            let dst_y = base.h - (base.h >> last);
            let dst_w = base.w >> level;
            let dst_h = base.h >> level;
            if last == 0 {
                let mut view = reduced.view_mut();
                let mut out = view.sub_image(0, dst_y, dst_w, dst_h);
                subsample_fused(base.view(), &mut out, &mut row_buf);
            } else {
                let src_y = base.h - (base.h >> (last - 1));
                let src_w = base.w >> last;
                let src_h = base.h >> last;
                let stride = reduced.stride;
                let (head, tail) = reduced.data_mut().split_at_mut(dst_y * stride);
                let input = Image::new(&head[src_y * stride..], src_w, src_h, stride);
                subsample_fused_slices(input, tail, dst_w, dst_h, stride, &mut row_buf);
            }
        }
        Self { base, reduced }
    }
}

impl PyramidLevels for SharedImagePyr {
    fn lvl(&self, level: usize) -> Image<'_, u16> {
        if level == 0 {
            return self.base.view();
        }
        self.reduced.view().sub_image(
            0,
            self.base.h - (self.base.h >> (level - 1)),
            self.base.w >> level,
            self.base.h >> level,
        )
    }
}

mod sealed {
    pub trait Sealed {}
    impl Sealed for u8 {}
    impl Sealed for u16 {}
}

/// The two integer pixel types accepted by the reference Gaussian pyramid.
pub trait PyramidPixel: sealed::Sealed + Copy + Default + Into<i32> {
    fn from_filtered(value: i32) -> Self;
}
impl PyramidPixel for u8 {
    fn from_filtered(value: i32) -> Self {
        value as Self
    }
}
impl PyramidPixel for u16 {
    fn from_filtered(value: i32) -> Self {
        value as Self
    }
}

/// Pyramid levels stored in a single mipmap, with level zero on the left.
#[derive(Debug, Default)]
pub struct ManagedImagePyr<T> {
    orig_w: usize,
    image: ManagedImage<T>,
}

/// Reflection at the upper image border, as used by the five-tap kernel.
#[must_use]
pub fn border101(coordinate: i32, size: i32) -> i32 {
    size - 1 - (size - 1 - coordinate).abs()
}

#[inline]
fn filter_horizontal_row<T: PyramidPixel>(buf: &[i32], out: &mut [T]) {
    let in_w = buf.len();
    let out_w = out.len();
    if out_w == 0 {
        return;
    }
    let in_w_i32 = in_w as i32;
    // Left border (column 0 needs reflected x-2, x-1).
    {
        let i0 = 2_usize.min(in_w - 1);
        let i1 = 1_usize.min(in_w - 1);
        let i3 = border101(1, in_w_i32) as usize;
        let i4 = border101(2, in_w_i32) as usize;
        let sum = buf[i0] + 4 * buf[i1] + 6 * buf[0] + 4 * buf[i3] + buf[i4];
        out[0] = T::from_filtered((sum + (1 << 7)) >> 8);
    }
    // Interior: 2*col - 2 >= 0 and 2*col + 2 < in_w => 1 <= col <= (in_w - 3) / 2.
    let interior_end = if in_w >= 3 {
        ((in_w - 3) / 2 + 1).min(out_w)
    } else {
        1
    };
    if interior_end > 1 {
        let windows = buf.windows(5).step_by(2);
        for (dst, win) in out[1..interior_end].iter_mut().zip(windows) {
            let sum = win[0] + 4 * win[1] + 6 * win[2] + 4 * win[3] + win[4];
            *dst = T::from_filtered((sum + (1 << 7)) >> 8);
        }
    }
    // Right border.
    for (col, dst) in out.iter_mut().enumerate().skip(interior_end.max(1)) {
        let center = 2 * col;
        let i0 = center.abs_diff(2);
        let i1 = center.abs_diff(1);
        let i3 = border101((center + 1) as i32, in_w_i32) as usize;
        let i4 = border101((center + 2) as i32, in_w_i32) as usize;
        let sum = buf[i0] + 4 * buf[i1] + 6 * buf[center] + 4 * buf[i3] + buf[i4];
        *dst = T::from_filtered((sum + (1 << 7)) >> 8);
    }
}

fn subsample_fused_slices<T: PyramidPixel>(
    image: Image<'_, T>,
    out_data: &mut [T],
    out_w: usize,
    out_h: usize,
    out_stride: usize,
    row_buf: &mut [i32],
) {
    let w = image.w;
    let h_i32 = image.h as i32;
    let buf = &mut row_buf[..w];
    for row in 0..out_h {
        let center = 2 * row;
        let r0 = &image.row(center.abs_diff(2))[..w];
        let r1 = &image.row(center.abs_diff(1))[..w];
        let r2 = &image.row(center)[..w];
        let r3 = &image.row(border101((center + 1) as i32, h_i32) as usize)[..w];
        let r4 = &image.row(border101((center + 2) as i32, h_i32) as usize)[..w];
        for (x, dst) in buf.iter_mut().enumerate() {
            *dst = Into::<i32>::into(r0[x])
                + 4 * Into::<i32>::into(r1[x])
                + 6 * Into::<i32>::into(r2[x])
                + 4 * Into::<i32>::into(r3[x])
                + Into::<i32>::into(r4[x]);
        }
        filter_horizontal_row(
            buf,
            &mut out_data[row * out_stride..row * out_stride + out_w],
        );
    }
}

fn subsample_fused<T: PyramidPixel>(
    image: Image<'_, T>,
    output: &mut ImageMut<'_, T>,
    row_buf: &mut [i32],
) {
    let w = image.w;
    let h_i32 = image.h as i32;
    let buf = &mut row_buf[..w];
    for row in 0..output.h {
        let center = 2 * row;
        let r0 = &image.row(center.abs_diff(2))[..w];
        let r1 = &image.row(center.abs_diff(1))[..w];
        let r2 = &image.row(center)[..w];
        let r3 = &image.row(border101((center + 1) as i32, h_i32) as usize)[..w];
        let r4 = &image.row(border101((center + 2) as i32, h_i32) as usize)[..w];
        for (x, dst) in buf.iter_mut().enumerate() {
            *dst = Into::<i32>::into(r0[x])
                + 4 * Into::<i32>::into(r1[x])
                + 6 * Into::<i32>::into(r2[x])
                + 4 * Into::<i32>::into(r3[x])
                + Into::<i32>::into(r4[x]);
        }
        filter_horizontal_row(buf, output.row_mut(row));
    }
}

fn vertical<T: PyramidPixel>(image: Image<'_, T>, output_height: usize) -> ManagedImage<i32> {
    let mut accumulator = ManagedImage::<i32>::new(image.w, output_height);
    let h_i32 = image.h as i32;
    let mut acc_view = accumulator.view_mut();
    for row in 0..output_height {
        let center = 2 * row;
        let r0 = image.row(center.abs_diff(2));
        let r1 = image.row(center.abs_diff(1));
        let r2 = image.row(center);
        let r3 = image.row(border101((center + 1) as i32, h_i32) as usize);
        let r4 = image.row(border101((center + 2) as i32, h_i32) as usize);
        let dst = acc_view.row_mut(row);
        for x in 0..image.w {
            dst[x] = Into::<i32>::into(r0[x])
                + 4 * Into::<i32>::into(r1[x])
                + 6 * Into::<i32>::into(r2[x])
                + 4 * Into::<i32>::into(r3[x])
                + Into::<i32>::into(r4[x]);
        }
    }
    accumulator
}

fn horizontal<T: PyramidPixel>(accumulator: Image<'_, i32>, output: &mut ImageMut<'_, T>) {
    for row in 0..output.h {
        filter_horizontal_row(accumulator.row(row), output.row_mut(row));
    }
}

impl<T: PyramidPixel> ManagedImagePyr<T> {
    /// Creates level zero and `num_levels` successive half-resolution levels.
    /// # Panics
    /// Panics if dimensions overflow or a nonempty convolution requires samples
    /// outside the input (a dimension smaller than three pixels).
    #[must_use]
    pub fn new(source: &ManagedImage<T>, num_levels: usize) -> Self {
        let mut result = Self::default();
        result.set_from_image(source, num_levels);
        result
    }

    /// Copies level zero and computes Gaussian levels using integer rounding.
    /// # Panics
    /// Has the same dimension requirements as [`Self::new`].
    pub fn set_from_image(&mut self, source: &ManagedImage<T>, num_levels: usize) {
        self.orig_w = source.w;
        let width = source
            .w
            .checked_add(source.w / 2)
            .expect("mipmap width overflow");
        if self.image.w == width && self.image.h == source.h && self.image.stride == width {
            self.image.view_mut().fill(T::default());
        } else {
            self.image = ManagedImage::new(width, source.h);
        }
        self.image
            .view_mut()
            .sub_image(0, 0, source.w, source.h)
            .copy_from(source.view());
        for level in 0..num_levels {
            let input = self.lvl(level);
            let accumulator = vertical(input, input.h / 2);
            let [x, y] = self.lvl_offset(level + 1);
            let width = self.orig_w >> (level + 1);
            let height = self.image.h >> (level + 1);
            let mut view = self.image.view_mut();
            horizontal(accumulator.view(), &mut view.sub_image(x, y, width, height));
        }
    }

    /// Applies the separable `[1,4,6,4,1]` Gaussian and downsamples by two.
    /// # Panics
    /// Panics for mismatched output dimensions or out-of-bounds kernel samples.
    pub fn subsample(input: Image<'_, T>, output: &mut ImageMut<'_, T>) {
        assert_eq!((output.w, output.h), (input.w / 2, input.h / 2));
        let mut row_buf = vec![0_i32; input.w];
        subsample_fused(input, output, &mut row_buf);
    }
}

impl<T> ManagedImagePyr<T> {
    /// Returns the offset of a level within the mipmap.
    /// # Panics
    /// Panics if the level cannot be represented by a machine-word shift.
    #[must_use]
    pub fn lvl_offset(&self, level: usize) -> [usize; 2] {
        let x = if level == 0 { 0 } else { self.orig_w };
        let y = if level <= 1 {
            0
        } else {
            self.image.h - (self.image.h >> (level - 1))
        };
        [x, y]
    }

    /// Returns a borrowed level, including its shared mipmap pitch.
    /// # Panics
    /// Panics if the level cannot be represented by a machine-word shift.
    #[must_use]
    pub fn lvl(&self, level: usize) -> Image<'_, T> {
        let [x, y] = self.lvl_offset(level);
        self.image
            .view()
            .sub_image(x, y, self.orig_w >> level, self.image.h >> level)
    }

    #[must_use]
    pub fn mipmap(&self) -> Image<'_, T> {
        self.image.view()
    }
}
