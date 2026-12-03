//! 接收端只在消息的全部分片到齐后解码；分片缺失、乱序或跨会话时丢弃整条消息并计数。

use std::io::{self, Read, Write};
use std::ops::Range;

/// 两端驱动重试这些错误，保留 reader 中已收到的帧前缀。
#[must_use]
pub fn is_retryable(error: &io::Error) -> bool {
    matches!(
        error.kind(),
        io::ErrorKind::WouldBlock | io::ErrorKind::TimedOut | io::ErrorKind::Interrupted
    )
}

use crate::protocol::{
    Header, Kind, MAX_FRAGMENT, MAX_MESSAGE, Message, decode_header, encode_header,
};

#[derive(Clone, Debug, PartialEq)]
pub struct Frame {
    /// 该消息首片的帧头（分片信息已归一化为单条消息）。
    pub header: Header,
    pub message: Message,
}

/// 会话内按消息序号发送的帧写入器。
pub struct FrameWriter<W: Write> {
    inner: W,
    session: u64,
    seq: u64,
}

impl<W: Write> FrameWriter<W> {
    /// 以默认会话号 `0` 创建写入器。
    pub const fn new(inner: W) -> Self {
        Self {
            inner,
            session: 0,
            seq: 0,
        }
    }

    #[must_use]
    pub const fn session(&self) -> u64 {
        self.session
    }

    /// 切换会话号并重置序号；跨会话残留帧不会与新会话混用。
    pub const fn set_session(&mut self, session: u64) {
        self.session = session;
        self.seq = 0;
    }

    pub fn into_inner(self) -> W {
        self.inner
    }

    pub fn get_mut(&mut self) -> &mut W {
        &mut self.inner
    }

    /// 写入一条消息（必要时分片）。
    ///
    /// # Errors
    /// 消息体超过 [`MAX_MESSAGE`] 或底层写入失败。
    pub fn write_message(&mut self, message: &Message) -> io::Result<()> {
        let body = message.encode();
        self.write_parts(message.kind(), message.capture_time(), &[&body])
    }

    /// 写入一条由多段拼成的消息体，不构造整条消息的中间 `Vec`。
    ///
    /// 图像分块用「块头 + 像素切片」两段直接写，避免 16 KiB 块体再拷一次。
    ///
    /// # Errors
    /// 消息体超过 [`MAX_MESSAGE`]、分片过多或底层写入失败。
    pub fn write_parts(
        &mut self,
        kind: Kind,
        capture_time: f64,
        parts: &[&[u8]],
    ) -> io::Result<()> {
        let total: usize = parts.iter().map(|part| part.len()).sum();
        if total > MAX_MESSAGE {
            return Err(io::Error::new(
                io::ErrorKind::InvalidInput,
                "hil message exceeds maximum size",
            ));
        }
        let chunks = total.div_ceil(MAX_FRAGMENT).max(1);
        let fragment_count = u16::try_from(chunks).map_err(|_| {
            io::Error::new(
                io::ErrorKind::InvalidInput,
                "hil message has too many fragments",
            )
        })?;
        let seq = self.seq;
        if total <= MAX_FRAGMENT {
            let header = Header {
                kind,
                session: self.session,
                seq,
                capture_time,
                fragment_index: 0,
                fragment_count,
                payload_len: u32::try_from(total).unwrap_or(0),
            };
            self.inner.write_all(&encode_header(&header))?;
            for part in parts {
                self.inner.write_all(part)?;
            }
        } else {
            let mut index = 0_u16;
            let mut remaining = total;
            let mut part_index = 0_usize;
            let mut offset = 0_usize;
            while remaining > 0 {
                let take = remaining.min(MAX_FRAGMENT);
                let header = Header {
                    kind,
                    session: self.session,
                    seq,
                    capture_time,
                    fragment_index: index,
                    fragment_count,
                    payload_len: u32::try_from(take).unwrap_or(0),
                };
                self.inner.write_all(&encode_header(&header))?;
                let mut left = take;
                while left > 0 {
                    while part_index < parts.len() && offset == parts[part_index].len() {
                        part_index += 1;
                        offset = 0;
                    }
                    let part = parts[part_index];
                    let available = part.len() - offset;
                    let n = left.min(available);
                    self.inner.write_all(&part[offset..offset + n])?;
                    offset += n;
                    left -= n;
                }
                remaining -= take;
                index = index.saturating_add(1);
            }
        }
        self.seq = self.seq.wrapping_add(1);
        self.inner.flush()
    }
}

struct Pending {
    kind: Kind,
    session: u64,
    seq: u64,
    capture_time: f64,
    fragment_count: u16,
    next_index: u16,
    body: Vec<u8>,
}

/// 流式帧读取器：内部缓冲不足时继续读取底层流。
pub struct FrameReader<R: Read> {
    inner: R,
    buffer: Vec<u8>,
    unread: Range<usize>,
    pending: Option<Pending>,
    dropped: u64,
}

impl<R: Read> FrameReader<R> {
    /// Access the underlying endpoint's I/O counters between complete frames.
    pub fn get_mut(&mut self) -> &mut R {
        &mut self.inner
    }

    pub const fn new(inner: R) -> Self {
        Self {
            inner,
            buffer: Vec::new(),
            unread: 0..0,
            pending: None,
            dropped: 0,
        }
    }

    /// 因分片缺失、乱序或解码失败丢弃的消息数。
    #[must_use]
    pub const fn dropped(&self) -> u64 {
        self.dropped
    }

    pub fn into_inner(self) -> R {
        self.inner
    }

    /// 读取下一条完整消息的原始消息体（不在这里解码）。
    ///
    /// 图像分块走这条路径：调用方拿到 `Vec` 后直接把像素拷进目标缓冲，
    /// 避免 `Message::decode` 再复制一次。
    ///
    /// # Errors
    /// 底层读取失败、流提前结束或帧头/消息体非法。
    pub fn read_raw(&mut self) -> io::Result<(Header, Vec<u8>)> {
        loop {
            self.fill(crate::protocol::HEADER_LEN)?;
            let mut raw = [0_u8; crate::protocol::HEADER_LEN];
            raw.copy_from_slice(&self.buffer[self.unread.clone()][..crate::protocol::HEADER_LEN]);
            let header = decode_header(&raw)?;
            let frame_len = crate::protocol::HEADER_LEN + header.payload_len as usize;
            self.fill(frame_len)?;
            let end = self.unread.start + frame_len;
            let payload = self.unread.start + crate::protocol::HEADER_LEN..end;
            self.unread.start = end;
            if let Some(result) = self.accept_raw(header, payload) {
                return Ok(result);
            }
        }
    }

    /// 读取下一条完整消息并解码。
    ///
    /// # Errors
    /// 底层读取失败、流提前结束或帧头/消息体非法。
    pub fn read_frame(&mut self) -> io::Result<Frame> {
        let (header, body) = self.read_raw()?;
        let message = Message::decode(header.kind, &body)
            .map_err(|error| decode_error(header.kind, &error))?;
        Ok(Frame { header, message })
    }

    fn accept_raw(&mut self, header: Header, payload: Range<usize>) -> Option<(Header, Vec<u8>)> {
        let payload = &self.buffer[payload];
        if header.fragment_count == 1 {
            if self.pending.take().is_some() {
                self.dropped = self.dropped.saturating_add(1);
            }
            return Some((header, payload.to_vec()));
        }
        if header.fragment_index == 0 {
            if self.pending.take().is_some() {
                self.dropped = self.dropped.saturating_add(1);
            }
            self.pending = Some(Pending {
                kind: header.kind,
                session: header.session,
                seq: header.seq,
                capture_time: header.capture_time,
                fragment_count: header.fragment_count,
                next_index: 1,
                body: payload.to_vec(),
            });
            return None;
        }
        let Some(pending) = self.pending.as_mut() else {
            self.dropped = self.dropped.saturating_add(1);
            return None;
        };
        if pending.kind != header.kind
            || pending.session != header.session
            || pending.seq != header.seq
            || pending.fragment_count != header.fragment_count
            || pending.next_index != header.fragment_index
        {
            self.pending = None;
            self.dropped = self.dropped.saturating_add(1);
            return None;
        }
        if pending.body.len().saturating_add(payload.len()) > MAX_MESSAGE {
            self.pending = None;
            self.dropped = self.dropped.saturating_add(1);
            return None;
        }
        pending.body.extend_from_slice(payload);
        pending.next_index = pending.next_index.saturating_add(1);
        if pending.next_index < pending.fragment_count {
            return None;
        }
        let pending = self.pending.take().expect("pending fragment set above");
        Some((
            Header {
                kind: pending.kind,
                session: pending.session,
                seq: pending.seq,
                capture_time: pending.capture_time,
                fragment_index: 0,
                fragment_count: pending.fragment_count,
                payload_len: u32::try_from(pending.body.len()).unwrap_or(0),
            },
            pending.body,
        ))
    }

    fn fill(&mut self, wanted: usize) -> io::Result<()> {
        const USB_READ_SIZE: usize = 64 * 1024;
        if self.unread.len() >= wanted {
            return Ok(());
        }
        if self.unread.start > 0 {
            self.buffer.copy_within(self.unread.clone(), 0);
            self.unread = 0..self.unread.len();
        }
        if self.buffer.is_empty() {
            // One partial fragment can precede a full FunctionFS endpoint read.
            self.buffer.resize(
                USB_READ_SIZE + crate::protocol::HEADER_LEN + MAX_FRAGMENT,
                0,
            );
        }
        while self.unread.len() < wanted {
            let start = self.unread.end;
            let read = self
                .inner
                .read(&mut self.buffer[start..start + USB_READ_SIZE])?;
            if read == 0 {
                return Err(io::Error::new(
                    io::ErrorKind::UnexpectedEof,
                    "hil stream closed",
                ));
            }
            self.unread.end += read;
        }
        Ok(())
    }
}

fn decode_error(kind: Kind, error: &io::Error) -> io::Error {
    io::Error::new(error.kind(), format!("decode {}: {error}", kind.name()))
}

#[cfg(test)]
mod tests {
    use super::*;
    use firefly_pubsub::camera::DepthImageMessage;
    use firefly_pubsub::sticks::SticksMessage;

    fn roundtrip(message: &Message, session: u64) -> Message {
        let mut bytes = Vec::new();
        let mut writer = FrameWriter::new(&mut bytes);
        writer.set_session(session);
        writer.write_message(message).unwrap();
        let mut reader = FrameReader::new(bytes.as_slice());
        let frame = reader.read_frame().unwrap();
        assert_eq!(frame.header.session, session);
        assert_eq!(&frame.message, message);
        frame.message
    }

    #[test]
    fn control_roundtrip() {
        let message = Message::Sticks(SticksMessage {
            state_time: 12.5,
            channels: [1000, 1500, 1750, 2000],
        });
        roundtrip(&message, 42);
    }

    #[test]
    fn board_planner_evidence_preserves_goal_alignment_and_completion() {
        use firefly_pubsub::{reference::ReferenceMessage, trajectory::PlannerStatusMessage};
        for message in [
            Message::Reference(ReferenceMessage {
                timestamp: 12.5,
                position_x: 22.,
                position_y: -1.,
                position_z: 1.595,
                velocity_x: 2.,
                velocity_y: 3.,
                velocity_z: 4.,
                acceleration_x: 5.,
                acceleration_y: 6.,
                acceleration_z: 7.,
                yaw: 0.5,
                yaw_dot: -0.25,
                alignment_translation: [1., 2., 3.],
                alignment_rotation: [0., 0., 0.6, 0.8],
                has_alignment: 1,
                goal_timestamp: 1_794_740_646.245_043,
            }),
            Message::PlannerStatus(PlannerStatusMessage {
                timestamp: 12.5,
                goal_timestamp: 1_794_740_646.245_043,
                finished: 1,
                passed: 1,
            }),
        ] {
            assert_eq!(message.kind().link(), crate::protocol::Link::Actuator);
            assert_eq!(message.capture_time(), 12.5);
            assert!(
                Message::decode(
                    message.kind(),
                    &message.encode()[..message.encode().len() - 1]
                )
                .is_err()
            );
            roundtrip(&message, 42);
        }
    }

    #[test]
    fn handshake_carries_role_session_and_endpoint_status() {
        use crate::protocol::{Hello, HelloAck, ROLE_HOST};
        let hello = Message::Hello(Hello {
            role: ROLE_HOST,
            session: 17,
        });
        let ack = Message::HelloAck(HelloAck {
            status: 0,
            board_session: 25,
            uptime_s: 1.5,
        });
        assert_eq!(hello.encode().len(), 9);
        assert_eq!(ack.encode().len(), 17);
        roundtrip(&hello, 17);
        roundtrip(&ack, 25);
    }

    #[test]
    fn malformed_header_length_is_rejected() {
        let mut bytes = Vec::new();
        FrameWriter::new(&mut bytes)
            .write_message(&Message::Ping(7))
            .unwrap();
        bytes[6..8].copy_from_slice(&0_u16.to_le_bytes());
        let error = FrameReader::new(bytes.as_slice()).read_frame().unwrap_err();
        assert_eq!(error.kind(), io::ErrorKind::InvalidData);
        assert_eq!(error.to_string(), "frame header length");
    }

    struct PauseOnce {
        bytes: io::Cursor<Vec<u8>>,
        offset: usize,
        error: Option<io::ErrorKind>,
    }

    impl Read for PauseOnce {
        fn read(&mut self, buffer: &mut [u8]) -> io::Result<usize> {
            let position = self.bytes.position() as usize;
            if position == self.offset
                && let Some(error) = self.error.take()
            {
                return Err(io::Error::from(error));
            }
            let limit = if self.error.is_some() {
                buffer.len().min(self.offset - position)
            } else {
                buffer.len()
            };
            self.bytes.read(&mut buffer[..limit])
        }
    }

    fn retry_after_pause(message: &Message, offset: usize) {
        for error in [
            io::ErrorKind::WouldBlock,
            io::ErrorKind::TimedOut,
            io::ErrorKind::Interrupted,
        ] {
            let mut writer = FrameWriter::new(Vec::new());
            writer.set_session(42);
            writer.write_message(message).unwrap();
            writer.write_message(&Message::Ping(123)).unwrap();
            let mut reader = FrameReader::new(PauseOnce {
                bytes: io::Cursor::new(writer.into_inner()),
                offset,
                error: Some(error),
            });
            assert_eq!(reader.read_frame().unwrap_err().kind(), error);
            let frame = reader.read_frame().expect("resume the interrupted frame");
            assert_eq!(&frame.message, message, "{error:?} at byte {offset}");
            assert_eq!(frame.header.session, 42);
            assert_eq!(reader.read_frame().unwrap().message, Message::Ping(123));
            assert_eq!(reader.dropped(), 0);
            assert_eq!(
                reader.read_raw().unwrap_err().kind(),
                io::ErrorKind::UnexpectedEof
            );
        }
    }

    #[test]
    fn retryable_errors_preserve_partial_headers() {
        retry_after_pause(&Message::Ping(456), 17);
    }

    #[test]
    fn retryable_errors_preserve_partial_bodies() {
        retry_after_pause(&Message::Ping(456), crate::protocol::HEADER_LEN + 3);
    }

    #[test]
    fn retryable_errors_preserve_pending_fragments() {
        let mut image = Box::new(DepthImageMessage {
            timestamp: 3.25,
            width: 320,
            height: 240,
            ..DepthImageMessage::default()
        });
        image.data.fill(17.);
        let message = Message::Depth(image);
        retry_after_pause(&message, crate::protocol::HEADER_LEN * 2 + MAX_FRAGMENT + 3);
    }

    #[test]
    fn unknown_message_kind_is_rejected_before_decoding() {
        let mut writer = FrameWriter::new(Vec::new());
        writer.write_message(&Message::Ping(123)).unwrap();
        let mut bytes = writer.into_inner();
        bytes[4..6].copy_from_slice(&u16::MAX.to_le_bytes());
        let error = FrameReader::new(bytes.as_slice()).read_frame().unwrap_err();
        assert_eq!(error.kind(), std::io::ErrorKind::InvalidData);
    }

    #[test]
    fn goal_heading_survives_usb_framing() {
        let message = Message::Goal(firefly_pubsub::goal::GoalMessage {
            timestamp: 12.5,
            position_x: 1.0,
            position_y: -2.0,
            position_z: 3.0,
            yaw: 1.25,
            max_drop_below_goal_m: 0.4,
            has_yaw: 1,
            ..Default::default()
        });
        let Message::Goal(decoded) = roundtrip(&message, 42) else {
            panic!("goal")
        };
        assert_eq!(decoded.yaw, 1.25);
        assert_eq!(decoded.has_yaw, 1);
        assert_eq!(decoded.max_drop_below_goal_m, 0.4);
        let pass = Message::Goal(firefly_pubsub::goal::GoalMessage {
            arrival: firefly_pubsub::goal::PASS,
            next_position: [3., 2., 1.],
            ..Default::default()
        });
        assert_eq!(roundtrip(&pass, 43), pass);
    }

    #[test]
    fn log_integrity_and_trace_survive_usb_framing() {
        let message = firefly_pubsub::log::LogMessage {
            sequence: 23,
            dropped_records: 7,
            trace_id_hi: 123,
            trace_id_lo: 456,
            ..Default::default()
        };
        let Message::Log(decoded) = roundtrip(&Message::Log(message), 42) else {
            panic!("log")
        };
        assert_eq!(decoded.sequence, 23);
        assert_eq!(decoded.dropped_records, 7);
        assert_eq!((decoded.trace_id_hi, decoded.trace_id_lo), (123, 456));
    }

    #[test]
    fn depth_image_is_fragmented_and_reassembled() {
        let mut image = Box::new(DepthImageMessage {
            timestamp: 3.25,
            width: 320,
            height: 240,
            ..DepthImageMessage::default()
        });
        for (index, pixel) in image.data.iter_mut().enumerate() {
            *pixel = f32::from((index % 251) as u8);
        }
        let message = Message::Depth(image);
        let mut bytes = Vec::new();
        let mut writer = FrameWriter::new(&mut bytes);
        writer.set_session(9);
        writer.write_message(&message).unwrap();
        let frames = bytes
            .len()
            .div_ceil(MAX_FRAGMENT + crate::protocol::HEADER_LEN);
        assert!(frames > 1, "image should span multiple fragments");

        let mut reader = FrameReader::new(bytes.as_slice());
        let frame = reader.read_frame().unwrap();
        assert_eq!(frame.message, message);
        assert_eq!(frame.header.fragment_count as usize, frames);
        assert_eq!(reader.dropped(), 0);
    }

    #[test]
    fn incomplete_message_is_dropped_not_reassembled() {
        let message = Message::Imu(vec![firefly_pubsub::imu::ImuMessage::default()]);
        let body = message.encode();
        let header = Header {
            kind: Kind::Imu,
            session: 1,
            seq: 5,
            capture_time: 0.0,
            fragment_index: 0,
            fragment_count: 2,
            payload_len: 1,
        };
        let mut bytes = Vec::new();
        bytes.extend_from_slice(&encode_header(&header));
        bytes.push(body[0]);
        let mut writer = FrameWriter::new(&mut bytes);
        writer.set_session(1);
        writer
            .write_message(&Message::Sticks(SticksMessage::default()))
            .unwrap();

        let mut reader = FrameReader::new(bytes.as_slice());
        let frame = reader.read_frame().unwrap();
        assert!(matches!(frame.message, Message::Sticks(_)));
        assert_eq!(reader.dropped(), 1);
    }

    #[test]
    fn airframe_roundtrip_preserves_every_field() {
        let message = Message::Airframe(firefly_pubsub::plant::AirframeMessage {
            timestamp: 12.5,
            mass: 0.219,
            inertia_x: 2.71e-4,
            inertia_y: 3.28e-4,
            inertia_z: 5.57e-4,
            linear_drag: 0.11,
            angular_drag: 0.22,
            rotor_positions: [
                [0.1, 0.2, 0.3],
                [-0.1, 0.2, 0.3],
                [0.1, -0.2, 0.3],
                [-0.1, -0.2, 0.3],
            ],
            rotor_spins: [1.0, -1.0, -1.0, 1.0],
            max_thrust_per_motor: 1.61,
            torque_coefficient: 0.011,
        });
        let mut bytes = Vec::new();
        let mut writer = FrameWriter::new(&mut bytes);
        writer.set_session(3);
        writer.write_message(&message).unwrap();
        let mut reader = FrameReader::new(bytes.as_slice());
        let Message::Airframe(decoded) = reader.read_frame().unwrap().message else {
            panic!("expected airframe");
        };
        assert!((decoded.mass - 0.219).abs() < 1e-12);
        assert!((decoded.inertia_x - 2.71e-4).abs() < 1e-15);
        assert!((decoded.inertia_z - 5.57e-4).abs() < 1e-15);
        assert!((decoded.linear_drag - 0.11).abs() < 1e-12);
        assert!((decoded.angular_drag - 0.22).abs() < 1e-12);
        assert!((decoded.rotor_positions[2][1] + 0.2).abs() < 1e-12);
        assert!((decoded.rotor_spins[1] + 1.0).abs() < 1e-12);
        assert!((decoded.max_thrust_per_motor - 1.61).abs() < 1e-12);
        assert!((decoded.torque_coefficient - 0.011).abs() < 1e-12);
    }

    #[test]
    fn image_chunk_roundtrip_preserves_bytes() {
        let header = crate::protocol::ImageChunkHeader {
            timestamp: 3.5,
            sensor_id: crate::protocol::STEREO_CHUNK_SENSOR,
            image_id: 9,
            chunk_index: 1,
            chunk_count: 3,
        };
        let data = vec![7_u8; 1024];
        let mut bytes = Vec::new();
        let mut writer = FrameWriter::new(&mut bytes);
        writer
            .write_parts(
                Kind::ImageChunk,
                header.timestamp,
                &[&header.encode(), &data],
            )
            .unwrap();
        let mut reader = FrameReader::new(bytes.as_slice());
        let (raw, body) = reader.read_raw().unwrap();
        assert_eq!(raw.kind, Kind::ImageChunk);
        assert_eq!(
            crate::protocol::ImageChunkHeader::decode(&body).unwrap(),
            header
        );
        assert_eq!(&body[crate::protocol::IMAGE_CHUNK_HEADER_LEN..], &data[..]);
    }

    #[test]
    fn write_parts_fragments_are_reassembled() {
        let data = vec![5_u8; 40 * 1024];
        let mut bytes = Vec::new();
        let mut writer = FrameWriter::new(&mut bytes);
        writer
            .write_parts(Kind::Scalar, 1.0, &[&data[..10 * 1024], &data[10 * 1024..]])
            .unwrap();
        let mut reader = FrameReader::new(bytes.as_slice());
        let (header, body) = reader.read_raw().unwrap();
        assert_eq!(header.fragment_count, 3);
        assert_eq!(body, data);
    }
}
