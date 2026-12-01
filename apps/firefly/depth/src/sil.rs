use crate::model::DepthModel;
use firefly_error::{Error, ErrorKind, Result};
use firefly_pubsub::camera::{IMAGE_HEIGHT, IMAGE_SIZE, IMAGE_WIDTH};
use ort::{session::Session, value::Tensor};

#[track_caller]
fn inference_error(error: impl Into<ort::Error>) -> Error {
    Error::caused_by(ErrorKind::Internal, "run ZipDepth ONNX", error.into())
}

fn input_pair<'a>(
    left: &'a [u8],
    right: &'a [u8],
) -> Result<(&'a [u8; IMAGE_SIZE], &'a [u8; IMAGE_SIZE])> {
    match (left.try_into(), right.try_into()) {
        (Ok(left), Ok(right)) => Ok((left, right)),
        _ => Err(Error::new(
            ErrorKind::InvalidData,
            "Stereo image dimensions differ from ZipDepth ONNX input",
        )),
    }
}

pub struct Model {
    session: Session,
    input: Tensor<u8>,
}

impl DepthModel for Model {
    fn open() -> Result<Self> {
        let env = ort::init().build().map_err(inference_error)?;
        let path = firefly_config::paths::models("zipdepth/metric-center-fine4-320.onnx");
        let session = Session::builder(&env)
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
            Tensor::from_array(([1, 2, IMAGE_HEIGHT, IMAGE_WIDTH], vec![0u8; 2 * IMAGE_SIZE]))
                .map_err(inference_error)?;
        Ok(Self { session, input })
    }

    fn run<T>(
        &mut self,
        left: &[u8],
        right: &[u8],
        consume: impl FnOnce(&[f32]) -> Result<T>,
    ) -> Result<T> {
        let (left, right) = input_pair(left, right)?;
        let (_, input) = self
            .input
            .try_extract_tensor_mut::<u8>()
            .map_err(inference_error)?;
        let (l, r) = input.split_at_mut(IMAGE_SIZE);
        l.copy_from_slice(left);
        r.copy_from_slice(right);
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
