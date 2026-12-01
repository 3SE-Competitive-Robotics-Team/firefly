//! Backend-neutral contract for metric stereo depth inference.
//!
//! The backend is selected at build time: the A733 NPU (`VIPLite`) on the board and the
//! ONNX Runtime on every other host. Both expose the same `Model` type through this module.

use firefly_error::Result;

#[cfg(all(target_os = "linux", target_arch = "aarch64"))]
#[path = "board.rs"]
mod backend;
#[cfg(not(all(target_os = "linux", target_arch = "aarch64")))]
#[path = "sil.rs"]
mod backend;

pub use backend::Model;

/// A stereo depth network loaded from its packaged model.
///
/// Implementations own the device session and accept one left/right grey pair per call. The
/// `impl FnOnce` parameter keeps the trait statically dispatched, so each build has one backend.
pub trait DepthModel: Sized {
    /// Load the packaged model for this backend.
    fn open() -> Result<Self>;

    /// Run one pair of `IMAGE_SIZE` grey planes and pass the metric depth map to `consume`.
    ///
    /// The map holds `IMAGE_HEIGHT * IMAGE_WIDTH` left-camera axial metres in row-major order.
    /// `consume` runs while the backend buffer is live, so it cannot outlive the call.
    fn run<T>(
        &mut self,
        left: &[u8],
        right: &[u8],
        consume: impl FnOnce(&[f32]) -> Result<T>,
    ) -> Result<T>;
}
