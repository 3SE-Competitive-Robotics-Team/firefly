//! Transport chunking must not change which messages are decoded.
//!
//! The USB reader keeps unread bytes in a compacting buffer, assembles fragments
//! from borrowed slices, and retries across read boundaries. These properties
//! cover arbitrary chunk sizes instead of a handful of pause offsets.

use firefly_hil::protocol::{Hello, Message};
use firefly_hil::{FrameReader, FrameWriter};
use firefly_pubsub::camera::{DepthImageMessage, IMAGE_HEIGHT, IMAGE_WIDTH};
use proptest::prelude::*;
use std::io::{self, Read};

/// Serves the encoded stream in prescribed chunk sizes, optionally injecting a
/// retryable error before selected read attempts.
struct Chunked {
    bytes: Vec<u8>,
    offset: usize,
    sizes: Vec<usize>,
    next: usize,
    errors: Vec<bool>,
    attempts: usize,
}

impl Chunked {
    fn new(bytes: Vec<u8>, sizes: Vec<usize>, errors: Vec<bool>) -> Self {
        assert!(!sizes.is_empty() && sizes.iter().all(|&size| size > 0));
        Self {
            bytes,
            offset: 0,
            sizes,
            next: 0,
            errors,
            attempts: 0,
        }
    }
}

impl Read for Chunked {
    fn read(&mut self, buffer: &mut [u8]) -> io::Result<usize> {
        let attempts = self.attempts;
        self.attempts += 1;
        if self.errors.get(attempts).copied().unwrap_or(false) {
            return Err(io::Error::from(io::ErrorKind::WouldBlock));
        }
        let remaining = self.bytes.len() - self.offset;
        if remaining == 0 {
            return Ok(0);
        }
        let requested = self.sizes[self.next % self.sizes.len()];
        self.next += 1;
        let length = requested.min(buffer.len()).min(remaining);
        buffer[..length].copy_from_slice(&self.bytes[self.offset..self.offset + length]);
        self.offset += length;
        Ok(length)
    }
}

/// Retries retryable transport errors while the reader keeps its buffered prefix.
fn read_frame(reader: &mut FrameReader<Chunked>) -> io::Result<firefly_hil::frame::Frame> {
    let mut retries = 0;
    loop {
        match reader.read_frame() {
            Err(error) if firefly_hil::frame::is_retryable(&error) => {
                retries += 1;
                assert!(retries < 10_000, "reader made no forward progress");
            }
            result => return result,
        }
    }
}

fn read_raw(reader: &mut FrameReader<Chunked>) -> io::Result<(firefly_hil::Header, Vec<u8>)> {
    let mut retries = 0;
    loop {
        match reader.read_raw() {
            Err(error) if firefly_hil::frame::is_retryable(&error) => {
                retries += 1;
                assert!(retries < 10_000, "reader made no forward progress");
            }
            result => return result,
        }
    }
}

fn depth() -> impl Strategy<Value = Message> {
    any::<f64>().prop_map(|timestamp| {
        let mut image = Box::new(DepthImageMessage {
            timestamp,
            width: IMAGE_WIDTH as u32,
            height: IMAGE_HEIGHT as u32,
            ..DepthImageMessage::default()
        });
        image.data.fill(timestamp as f32);
        Message::Depth(image)
    })
}

fn message() -> impl Strategy<Value = Message> {
    prop_oneof![
        any::<u64>().prop_map(Message::Ping),
        any::<u64>().prop_map(Message::Pong),
        any::<u8>().prop_map(Message::Bye),
        (any::<u8>(), any::<u64>())
            .prop_map(|(role, session)| Message::Hello(Hello { role, session })),
        // A large single fragment: headers and bodies still cross read boundaries.
        prop::collection::vec(any::<u8>(), 1..=8192)
            .prop_map(|payload| Message::MissionRequest(7, payload)),
        // 300 KiB depth frames span about twenty USB fragments.
        depth(),
    ]
}

proptest! {
    #![proptest_config(ProptestConfig::with_failure_persistence(
        proptest::test_runner::FileFailurePersistence::WithSource("proptest-regressions")
    ))]

    #[test]
    fn arbitrary_read_chunking_preserves_frames(
        first in message(),
        second in message(),
        chunk_sizes in prop::collection::vec(1usize..=97, 1..64),
        errors in prop::collection::vec(any::<bool>(), 0..96),
    ) {
        let mut writer = FrameWriter::new(Vec::new());
        writer.set_session(9);
        writer.write_message(&first).unwrap();
        writer.write_message(&second).unwrap();
        let expected_session = writer.session();
        let bytes = writer.into_inner();

        let mut reader = FrameReader::new(Chunked::new(bytes, chunk_sizes, errors));
        let frame = read_frame(&mut reader).unwrap();
        prop_assert_eq!(&frame.message, &first);
        prop_assert_eq!(frame.header.session, expected_session);

        let frame = read_frame(&mut reader).unwrap();
        prop_assert_eq!(&frame.message, &second);
        prop_assert_eq!(frame.header.session, expected_session);
        prop_assert_eq!(reader.dropped(), 0);
        prop_assert_eq!(
            read_frame(&mut reader).unwrap_err().kind(),
            io::ErrorKind::UnexpectedEof
        );
    }

    #[test]
    fn raw_and_decoded_paths_agree_under_arbitrary_chunking(
        first in message(),
        second in message(),
        chunk_sizes in prop::collection::vec(1usize..=97, 1..64),
        errors in prop::collection::vec(any::<bool>(), 0..96),
    ) {
        let mut writer = FrameWriter::new(Vec::new());
        writer.set_session(11);
        writer.write_message(&first).unwrap();
        writer.write_message(&second).unwrap();
        let expected_session = writer.session();
        let bytes = writer.into_inner();

        let mut reader = FrameReader::new(Chunked::new(bytes, chunk_sizes, errors));
        let (header, body) = read_raw(&mut reader).unwrap();
        prop_assert_eq!(header.session, expected_session);
        prop_assert_eq!(Message::decode(header.kind, &body).unwrap(), first);

        let (header, body) = read_raw(&mut reader).unwrap();
        prop_assert_eq!(header.session, expected_session);
        prop_assert_eq!(Message::decode(header.kind, &body).unwrap(), second);
        prop_assert_eq!(reader.dropped(), 0);
    }
}
