use crate::model::DepthModel;
use firefly_error::{Error, ErrorKind, Result};
use firefly_pubsub::camera::{IMAGE_HEIGHT, IMAGE_WIDTH, STEREO_SIZE, STEREO_WIDTH};
use ort::{session::Session, value::Tensor};

#[track_caller]
fn inference_error(error: impl Into<ort::Error>) -> Error {
    Error::caused_by(ErrorKind::Internal, "run ZipDepth ONNX", error.into())
}

pub struct Model {
    session: Session,
    input: Tensor<u8>,
}

impl DepthModel for Model {
    fn open() -> Result<Self> {
        let env = ort::init().build().map_err(inference_error)?;
        let path = firefly_config::paths::models("zipdepth/metric-center-fine4-640x240.onnx");
        let session = Session::builder(&env)
            .map_err(inference_error)?
            .with_auto_device(ort::session::builder::AutoDevicePolicy::PreferCPU)
            .map_err(inference_error)?
            .with_intra_threads(1)
            .map_err(inference_error)?
            .with_intra_op_spinning(false)
            .map_err(inference_error)?
            .commit_from_file(&path)
            .map_err(|e| {
                inference_error(e)
                    .with_operation("load ZipDepth ONNX")
                    .with_context("path", path.display())
            })?;
        let input =
            Tensor::from_array(([1, 1, IMAGE_HEIGHT, STEREO_WIDTH], vec![0u8; STEREO_SIZE]))
                .map_err(inference_error)?;
        Ok(Self { session, input })
    }

    fn run<T>(
        &mut self,
        write_input: impl FnOnce(&mut [u8]),
        consume: impl FnOnce(&[f32]) -> Result<T>,
    ) -> Result<T> {
        let (_, input) = self
            .input
            .try_extract_tensor_mut::<u8>()
            .map_err(inference_error)?;
        write_input(input);
        let outputs = self
            .session
            .run(ort::inputs!["pair" => &self.input])
            .map_err(inference_error)?;
        let metres = outputs
            .get("metres")
            .ok_or_else(|| Error::new(ErrorKind::InvalidData, "Missing ZipDepth metres output"))?;
        let (shape, data) = metres
            .try_extract_tensor::<f32>()
            .map_err(inference_error)?;
        if shape[..] != [1, 1, IMAGE_HEIGHT as i64, IMAGE_WIDTH as i64] {
            return Err(Error::new(
                ErrorKind::InvalidData,
                format!("Unexpected ZipDepth output shape {shape:?}"),
            ));
        }
        consume(data)
    }
}
