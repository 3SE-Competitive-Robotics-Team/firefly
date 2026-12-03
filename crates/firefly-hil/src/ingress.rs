use crate::{
    protocol::{
        Header, IMAGE_CHUNK_DATA_MAX, IMAGE_CHUNK_HEADER_LEN, ImageChunkHeader, Kind, Link,
        Message, STEREO_CHUNK_SENSOR,
    },
    topics::SensorPublishers,
};
use firefly_pubsub::camera::{
    DOWN_HEIGHT, DOWN_SENSOR_ID, DOWN_SIZE, DOWN_WIDTH, IMAGE_HEIGHT, IMAGE_WIDTH, STEREO_SIZE,
    STEREO_WIDTH,
};
use firefly_pubsub::{
    node::IpcNode,
    publish::Publisher,
    viz::{SCALAR_BUFFER_SIZE, ScalarMessage, VIZ_MAX_PUBLISHERS},
};
use std::{cell::Cell, io};

type Result<T> = io::Result<T>;

fn invalid(message: &str) -> io::Error {
    io::Error::new(io::ErrorKind::InvalidData, message)
}

struct Scalars {
    publisher: Publisher<ScalarMessage>,
    sequence: Cell<u64>,
}
impl Scalars {
    fn publish(&self, mut message: ScalarMessage) -> Result<()> {
        message.sequence = self.sequence.get();
        self.publisher
            .publish(message)
            .map_err(std::io::Error::other)?;
        self.sequence.set(message.sequence.wrapping_add(1));
        Ok(())
    }
}
struct IngressPorts {
    sensors: SensorPublishers,
    scalars: Scalars,
}

/// 同一入口处理所有下行数据；USB、字节流回归测试共用此实现。
pub struct SensorIngress {
    ports: IngressPorts,
    session: Option<u64>,
    assembly: Option<ChunkAssembly>,
}
impl SensorIngress {
    /// # Errors
    /// IPC 服务或端口创建失败。
    pub fn open(node: &IpcNode, prefix: &str) -> Result<Self> {
        Ok(Self {
            ports: IngressPorts {
                sensors: SensorPublishers::open(node, prefix)?,
                scalars: Scalars {
                    publisher: Publisher::with_topic_buffer_publishers(
                        node,
                        &crate::topics::topic(prefix, firefly_pubsub::viz::SCALAR_TOPIC),
                        Some(SCALAR_BUFFER_SIZE),
                        Some(VIZ_MAX_PUBLISHERS),
                    )
                    .map_err(std::io::Error::other)?,
                    sequence: Cell::new(0),
                },
            },
            session: None,
            assembly: None,
        })
    }
    /// Publish board-local one-second maxima at the triggering IMU batch's capture time.
    /// # Errors
    /// The board scalar publisher cannot deliver the measurement.
    pub fn publish_timing(&self, timestamp: f64, maxima: [std::time::Duration; 4]) -> Result<()> {
        let mut row = ScalarMessage::base(timestamp, "hil/board");
        row.scalars = maxima.map(|duration| duration.as_secs_f64());
        row.scalar_count = 4;
        self.ports.scalars.publish(row)
    }

    /// 返回本次发布的 IMU 样本数；坏格式、错误方向或板端应推断的 depth 流终止本次会话。
    /// # Errors
    /// 协议、图像重组、depth 拒收或 IPC 发布失败。
    pub fn accept_raw(&mut self, frame: Header, body: &[u8]) -> Result<usize> {
        let kind = frame.kind;
        if kind.link() != Link::Sensor {
            return Err(invalid("uplink message received on sensor endpoint"));
        }
        if self.session != Some(frame.session) {
            self.session = Some(frame.session);
            self.assembly = None;
        }
        if kind == Kind::ImageChunk {
            let header = ImageChunkHeader::decode(body)?;
            handle_chunk(
                &mut self.assembly,
                header,
                &body[IMAGE_CHUNK_HEADER_LEN..],
                &self.ports,
            )?;
            return Ok(0);
        }
        let message = Message::decode(kind, body)?;
        match message {
            Message::Imu(samples) => Ok(self.ports.sensors.publish_imu(&samples)?),
            Message::FcAttitude(attitude) => {
                self.ports
                    .sensors
                    .fc_attitude
                    .publish(attitude)
                    .map_err(io::Error::other)?;
                Ok(0)
            }
            Message::Hello(_) | Message::Ping(_) | Message::Bye(_) => Ok(0),
            request => {
                self.ports.sensors.requests.publish(request)?;
                Ok(0)
            }
        }
    }
}

struct ChunkAssembly {
    image_id: u32,
    sensor_id: u8,
    timestamp: f64,
    pixels: Vec<u8>,
    next_index: u16,
}

fn handle_chunk(
    assembly: &mut Option<ChunkAssembly>,
    header: ImageChunkHeader,
    pixels: &[u8],
    ports: &IngressPorts,
) -> Result<()> {
    let expected = match header.sensor_id {
        STEREO_CHUNK_SENSOR => STEREO_SIZE,
        3 => DOWN_SIZE,
        _ => return Err(invalid("depth is inferred onboard")),
    };
    let offset = usize::from(header.chunk_index) * IMAGE_CHUNK_DATA_MAX;
    if usize::from(header.chunk_count) != expected.div_ceil(IMAGE_CHUNK_DATA_MAX)
        || pixels.len() != (expected - offset).min(IMAGE_CHUNK_DATA_MAX)
    {
        return Err(invalid("incorrect image chunk length"));
    }
    let same_image = assembly.as_ref().is_some_and(|current| {
        current.image_id == header.image_id && current.sensor_id == header.sensor_id
    });
    if !same_image && header.chunk_index == 0 {
        *assembly = Some(ChunkAssembly {
            image_id: header.image_id,
            sensor_id: header.sensor_id,
            timestamp: header.timestamp,
            pixels: Vec::with_capacity(expected),
            next_index: 0,
        });
    } else if !same_image {
        return Ok(());
    }
    let current = assembly.as_mut().expect("matching image or first chunk");
    if header.timestamp.to_bits() != current.timestamp.to_bits() {
        return Err(invalid("inconsistent image chunk metadata"));
    }
    if header.chunk_index != current.next_index {
        if header.chunk_index > current.next_index {
            *assembly = None;
        }
        return Ok(());
    }
    current.pixels.extend_from_slice(pixels);
    current.next_index += 1;
    if current.next_index == header.chunk_count {
        let completed = assembly.take().expect("收齐后取出");
        publish_assembled(ports, completed)?;
    }
    Ok(())
}

fn publish_assembled(ports: &IngressPorts, image: ChunkAssembly) -> Result<()> {
    let ChunkAssembly {
        sensor_id,
        timestamp,
        pixels,
        ..
    } = image;
    match sensor_id {
        STEREO_CHUNK_SENSOR => {
            let packed: &[u8; STEREO_SIZE] = pixels
                .as_slice()
                .try_into()
                .map_err(|_| invalid("stereo image length"))?;
            ports
                .sensors
                .stereo
                .publish_packed(timestamp, packed)
                .map_err(std::io::Error::other)?;
            let sums = stereo_checksums(packed);
            for (entity, sum) in ["hil/camera/left", "hil/camera/right"]
                .into_iter()
                .zip(sums)
            {
                publish_checksum(ports, entity, timestamp, sum, IMAGE_WIDTH, IMAGE_HEIGHT)?;
            }
        }
        3 => {
            ports
                .sensors
                .down
                .publish_pixels(timestamp, DOWN_SENSOR_ID, pixels.iter().copied())
                .map_err(io::Error::other)?;
            let sum = pixels.iter().map(|&pixel| u64::from(pixel)).sum();
            publish_checksum(
                ports,
                "hil/camera/down",
                timestamp,
                sum,
                DOWN_WIDTH,
                DOWN_HEIGHT,
            )?;
        }
        _ => return Err(invalid("image chunk sensor")),
    }
    Ok(())
}

/// Pixel sums for the two 320 × 240 eyes of a packed stereo frame.
#[must_use]
pub fn stereo_checksums(pixels: &[u8; STEREO_SIZE]) -> [u64; 2] {
    let mut sums = [0_u64; 2];
    for row in pixels.as_chunks::<STEREO_WIDTH>().0 {
        let (left, right) = row.split_at(IMAGE_WIDTH);
        sums[0] += left.iter().map(|&pixel| u64::from(pixel)).sum::<u64>();
        sums[1] += right.iter().map(|&pixel| u64::from(pixel)).sum::<u64>();
    }
    sums
}

fn publish_checksum(
    ports: &IngressPorts,
    entity: &str,
    timestamp: f64,
    sum: u64,
    width: usize,
    height: usize,
) -> Result<()> {
    let mut scalar = ScalarMessage::base(timestamp, entity);
    scalar.scalars = [timestamp, sum as f64, width as f64, height as f64];
    scalar.scalar_count = 4;
    ports.scalars.publish(scalar)?;
    Ok(())
}
