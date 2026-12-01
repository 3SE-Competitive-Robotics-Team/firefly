use crate::model::DepthModel;
use firefly_error::{IoResultExt, Result};
use firefly_pubsub::camera::{IMAGE_HEIGHT, IMAGE_WIDTH};
use firefly_viplite::StereoNetwork;

pub struct Model(StereoNetwork);

impl DepthModel for Model {
    fn open() -> Result<Self> {
        let path = firefly_config::paths::models("zipdepth/metric-center-fine4-640x240.nb");
        let bytes = std::fs::read(&path).at_path("read ZipDepth NBG", &path)?;
        StereoNetwork::open(bytes, IMAGE_WIDTH, IMAGE_HEIGHT).map(Self)
    }

    fn run<T>(
        &mut self,
        write_input: impl FnOnce(&mut [u8]),
        consume: impl FnOnce(&[f32]) -> Result<T>,
    ) -> Result<T> {
        consume(self.0.run(write_input)?)
    }
}
