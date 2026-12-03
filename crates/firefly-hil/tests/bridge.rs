use firefly_hil::{
    FrameReader, FrameWriter, Header, Message,
    ingress::SensorIngress,
    protocol::{
        IMAGE_CHUNK_DATA_MAX, ImageChunk, ImageChunkHeader, Kind, Link, STEREO_CHUNK_SENSOR,
    },
    topics::{
        RequestsPublishers, RequestsSubscribers, SensorPublishers, SensorSubscribers,
        TelemetryPublishers, TelemetrySubscribers,
    },
};
use firefly_pubsub::{
    activity::{ActivityMessage, LANDING},
    attitude::{AttitudeMessage, FC_ATTITUDE_BUFFER_SIZE, FcAttitudeMessage},
    camera::{
        DOWN_SIZE, DownImageMessage, IMAGE_HEIGHT, IMAGE_WIDTH, STEREO_SIZE, STEREO_WIDTH,
        StereoImageMessage,
    },
    command::CommandMessage,
    event::TopicListener,
    goal::GoalMessage,
    imu::ImuMessage,
    landing::LandingTargetMessage,
    log::LogMessage,
    navigation::NavigationMessage,
    node::create_node,
    odom::OdomMessage,
    plant::AirframeMessage,
    reference::ReferenceMessage,
    request::MissionRequest,
    sticks::SticksMessage,
    subscriber::{Subscriber, SubscriberOptions},
    trajectory::PlannerStatusMessage,
    viz::{self, ScalarMessage, VizMessage, VoxelMessage},
};
use std::time::{SystemTime, UNIX_EPOCH};

fn prefix(name: &str) -> String {
    format!(
        "Test/Hil/{}/{}/{name}",
        std::process::id(),
        SystemTime::now()
            .duration_since(UNIX_EPOCH)
            .unwrap()
            .as_nanos()
    )
}

#[test]
fn mission_frames_preserve_request_identity_and_bound_the_payload() {
    use firefly_hil::protocol::Kind;
    let request = Message::MissionRequest(42, br#"{"op":"status"}"#.to_vec());
    let reply = Message::MissionReply(42, br#"{"Ok":{"ready":true}}"#.to_vec());
    for message in [request, reply] {
        let bytes = message.encode();
        assert_eq!(Message::decode(message.kind(), &bytes).unwrap(), message);
    }
    assert!(Message::decode(Kind::MissionReply, &[0; 8]).is_err());
    assert!(Message::decode(Kind::MissionRequest, &[0; 8201]).is_err());
}

fn ingest(ingress: &mut SensorIngress, messages: &[Message]) -> usize {
    ingest_session(ingress, 73, messages)
}

fn ingest_session(ingress: &mut SensorIngress, session: u64, messages: &[Message]) -> usize {
    let mut writer = FrameWriter::new(Vec::new());
    writer.set_session(session);
    for message in messages {
        writer.write_message(message).unwrap();
    }
    let bytes = writer.into_inner();
    let mut reader = FrameReader::new(bytes.as_slice());
    let mut imu = 0;
    while let Ok((header, body)) = reader.read_raw() {
        imu += ingress.accept_raw(header, &body).unwrap();
    }
    imu
}

#[test]
fn downlink_requests_use_the_same_native_ipc_contract() {
    let node = create_node().unwrap();
    let prefix = prefix("requests");
    let subscribers = RequestsSubscribers::open(&node, &prefix).unwrap();
    let mut ingress = SensorIngress::open(&node, &prefix).unwrap();
    let requests = vec![
        Message::Activity(ActivityMessage {
            timestamp: 3.,
            owner: 4,
            sequence: 1,
            mask: LANDING,
            lease_ms: 2000,
        }),
        Message::Command(CommandMessage {
            sequence: 17,
            ..Default::default()
        }),
        Message::Goal(GoalMessage {
            position_x: 4.,
            ..Default::default()
        }),
        Message::Airframe(AirframeMessage::default()),
    ];
    let host_prefix = format!("{prefix}/Host");
    let host = RequestsSubscribers::open(&node, &host_prefix).unwrap();
    let source = RequestsPublishers::open(&node, &host_prefix).unwrap();
    for message in &requests {
        source.publish(message.clone()).unwrap();
    }
    let mut routed = Vec::new();
    host.drain(None, |message| {
        routed.push(message);
        Ok(())
    })
    .unwrap();
    assert_eq!(routed, requests);
    ingest(&mut ingress, &routed);
    let mut actual = Vec::new();
    subscribers
        .drain(None, |message| {
            actual.push(message);
            Ok(())
        })
        .unwrap();
    assert_eq!(actual, requests);
    let invalid = Message::Activity(ActivityMessage {
        timestamp: 3.,
        owner: 4,
        sequence: 2,
        mask: 4,
        lease_ms: 2000,
    });
    let header = |kind| Header {
        kind,
        session: 73,
        seq: 0,
        capture_time: 3.,
        fragment_index: 0,
        fragment_count: 1,
        payload_len: 0,
    };
    assert!(
        ingress
            .accept_raw(header(invalid.kind()), &invalid.encode())
            .is_err()
    );
    assert!(ingress.accept_raw(header(Kind::Sticks), &[]).is_err());
}

#[test]
fn native_and_hil_request_ports_can_each_create_the_service_first() {
    use iceoryx2::prelude::{Config, NodeBuilder, ipc};

    for first in ["daemon", "consumers", "hil"] {
        let mut config = Config::default();
        config.global.prefix = format!("ffreq{}-{first}-", std::process::id())
            .as_str()
            .try_into()
            .unwrap();
        let node = NodeBuilder::new()
            .config(&config)
            .create::<ipc::Service>()
            .unwrap();
        let daemon = || {
            (
                CommandMessage::publisher(&node).unwrap(),
                GoalMessage::publisher(&node).unwrap(),
            )
        };
        let consumers = || {
            (
                CommandMessage::subscriber(&node).unwrap(),
                GoalMessage::subscriber(&node).unwrap(),
            )
        };
        let publishers = (first == "daemon").then(daemon);
        let subscribers = (first == "consumers").then(consumers);
        let relay = RequestsPublishers::open(&node, "Firefly").unwrap();
        let _daemon = publishers.unwrap_or_else(daemon);
        let (fc, planner) = subscribers.unwrap_or_else(consumers);
        let _ffctl = daemon();
        let _host_ingress = RequestsSubscribers::open(&node, "Firefly").unwrap();
        relay
            .publish(Message::Command(CommandMessage {
                sequence: 17,
                ..Default::default()
            }))
            .unwrap();
        relay
            .publish(Message::Goal(GoalMessage {
                timestamp: 19.,
                ..Default::default()
            }))
            .unwrap();
        assert_eq!(fc.receive().unwrap().unwrap().sequence, 17);
        assert_eq!(planner.receive().unwrap().unwrap().timestamp, 19.);
    }
}

#[test]
fn image_ports_allow_native_consumers_to_start_before_the_bridge() {
    let node = create_node().unwrap();
    let prefix = prefix("startup");
    let _stereo = Subscriber::<StereoImageMessage>::with_topic_and_buffer(
        &node,
        &format!("{prefix}/CameraStereo"),
        2,
    )
    .unwrap();
    let _down = Subscriber::<DownImageMessage>::with_topic_and_buffer(
        &node,
        &format!("{prefix}/CameraDown"),
        1,
    )
    .unwrap();
    let _source = firefly_hil::topics::SensorPublishers::open(&node, &prefix).unwrap();
    let _relay = firefly_hil::topics::SensorSubscribers::open(&node, &prefix).unwrap();
}

#[test]
fn cif_chunks_preserve_pixels_and_interleaved_imu_wakes_consumers() {
    let node = create_node().unwrap();
    let prefix = prefix("images");
    let down =
        Subscriber::<DownImageMessage>::with_topic(&node, &format!("{prefix}/CameraDown")).unwrap();
    let imu = Subscriber::<ImuMessage>::with_options(
        &node,
        &format!("{prefix}/Imu"),
        SubscriberOptions {
            buffer_size: 128,
            service_max_buffer_size: Some(128),
            max_publishers: Some(2),
        },
    )
    .unwrap();
    let events = TopicListener::with_topic(&node, &format!("{prefix}/Imu")).unwrap();
    let mut ingress = SensorIngress::open(&node, &prefix).unwrap();
    let pixels: Vec<u8> = (0..DOWN_SIZE).map(|i| (i % 251) as u8).collect();
    let chunks: Vec<Message> = pixels
        .chunks(IMAGE_CHUNK_DATA_MAX)
        .enumerate()
        .map(|(i, bytes)| {
            Message::ImageChunk(ImageChunk {
                header: ImageChunkHeader {
                    timestamp: 8.5,
                    sensor_id: 3,
                    image_id: 11,
                    chunk_index: i as u16,
                    chunk_count: pixels.len().div_ceil(IMAGE_CHUNK_DATA_MAX) as u16,
                },
                data: bytes.to_vec(),
            })
        })
        .collect();
    ingest(&mut ingress, &chunks[..2]);
    assert!(down.receive().unwrap().is_none());
    assert_eq!(
        ingest(
            &mut ingress,
            &[Message::Imu(vec![ImuMessage {
                timestamp: 8.51,
                ..Default::default()
            }])]
        ),
        1
    );
    assert_eq!(imu.receive().unwrap().unwrap().timestamp, 8.51);
    assert_eq!(events.drain().unwrap(), 1);
    ingest(&mut ingress, &chunks[2..]);
    let frame = down.receive().unwrap().expect("complete CIF frame");
    assert_eq!(
        (frame.timestamp, frame.width, frame.height, frame.sensor_id),
        (8.5, 352, 288, 3)
    );
    assert_eq!(frame.data.as_slice(), pixels);
    assert!(down.receive().unwrap().is_none());
}

#[test]
fn stereo_chunks_preserve_both_eyes_and_wake_once_after_the_complete_pair() {
    let node = create_node().unwrap();
    let prefix = prefix("stereo");
    let stereo_topic = format!("{prefix}/CameraStereo");
    let stereo =
        Subscriber::<StereoImageMessage>::with_topic_and_buffer(&node, &stereo_topic, 2).unwrap();
    let notifier = TopicListener::with_topic(&node, &stereo_topic).unwrap();
    let checksums = Subscriber::<ScalarMessage>::with_options(
        &node,
        &format!("{prefix}/VizScalars"),
        SubscriberOptions {
            buffer_size: viz::SCALAR_BUFFER_SIZE,
            service_max_buffer_size: Some(viz::SCALAR_BUFFER_SIZE),
            max_publishers: Some(viz::VIZ_MAX_PUBLISHERS),
        },
    )
    .unwrap();
    let mut ingress = SensorIngress::open(&node, &prefix).unwrap();
    let pixels: Vec<u8> = (0..STEREO_SIZE)
        .map(|i| {
            if i % STEREO_WIDTH < IMAGE_WIDTH {
                (i / STEREO_WIDTH % 127) as u8
            } else {
                128 + (i / STEREO_WIDTH % 127) as u8
            }
        })
        .collect();
    let stereo_chunks = |id: u32| {
        pixels
            .chunks(IMAGE_CHUNK_DATA_MAX)
            .enumerate()
            .map(|(index, data)| {
                Message::ImageChunk(ImageChunk {
                    header: ImageChunkHeader {
                        timestamp: 8.5,
                        sensor_id: STEREO_CHUNK_SENSOR,
                        image_id: id,
                        chunk_index: index as u16,
                        chunk_count: pixels.len().div_ceil(IMAGE_CHUNK_DATA_MAX) as u16,
                    },
                    data: data.to_vec(),
                })
            })
            .collect::<Vec<_>>()
    };
    let chunks = stereo_chunks(11);
    ingest(&mut ingress, &chunks[..2]);
    assert!(stereo.receive().unwrap().is_none());
    assert_eq!(notifier.drain().unwrap(), 0);
    // Losing a middle chunk discards the entire image, even if the missing chunk arrives later.
    ingest(&mut ingress, &chunks[3..]);
    ingest(&mut ingress, &chunks[2..3]);
    assert!(stereo.receive().unwrap().is_none());
    // Chunks with the same image ID in a different session cannot complete an old pair.
    ingest(&mut ingress, &chunks[..2]);
    ingest_session(&mut ingress, 74, &chunks[2..]);
    assert!(stereo.receive().unwrap().is_none());
    ingest(&mut ingress, &chunks[2..]);
    assert!(stereo.receive().unwrap().is_none());
    assert_eq!(notifier.drain().unwrap(), 0);
    let next = stereo_chunks(12);
    ingest_session(&mut ingress, 74, &next[..2]);
    ingest_session(
        &mut ingress,
        74,
        &[Message::Imu(vec![ImuMessage {
            timestamp: 8.51,
            ..Default::default()
        }])],
    );
    ingest_session(&mut ingress, 74, &next[2..]);
    let frame = stereo.receive().unwrap().expect("complete stereo pair");
    assert_eq!(frame.timestamp, 8.5);
    assert_eq!(frame.data.as_slice(), pixels);
    assert_eq!(frame.data.len(), STEREO_WIDTH * IMAGE_HEIGHT);
    assert_eq!(notifier.drain().unwrap(), 1);
    assert!(stereo.receive().unwrap().is_none());
    for (entity, offset) in [("hil/camera/left", 0), ("hil/camera/right", 128)] {
        let sum: usize = (0..IMAGE_HEIGHT)
            .map(|y| (y % 127 + offset) * IMAGE_WIDTH)
            .sum();
        let scalar = checksums.receive().unwrap().expect("per-eye checksum");
        assert_eq!(
            &scalar.entity[..scalar.entity_len as usize],
            entity.as_bytes()
        );
        assert_eq!(scalar.scalar_count, 4);
        assert_eq!(scalar.scalars, [8.5, sum as f64, 320., 240.]);
    }
    assert!(checksums.receive().unwrap().is_none());
}

#[test]
fn fc_attitude_downlink_preserves_capture_time_and_source_sequence() {
    let node = create_node().unwrap();
    let host = prefix("fc-attitude-host");
    let board = prefix("fc-attitude-board");
    let source = SensorPublishers::open(&node, &host).unwrap();
    let downlink = SensorSubscribers::open(&node, &host).unwrap();
    let pilot = Subscriber::<FcAttitudeMessage>::with_options(
        &node,
        &format!("{board}/FcAttitude"),
        SubscriberOptions {
            buffer_size: FC_ATTITUDE_BUFFER_SIZE,
            service_max_buffer_size: Some(FC_ATTITUDE_BUFFER_SIZE),
            max_publishers: Some(1),
        },
    )
    .unwrap();
    let mut ingress = SensorIngress::open(&node, &board).unwrap();
    let expected = [
        FcAttitudeMessage::new(1.25, 19, 6, [0.5, -0.5, 0.5, 0.5]),
        FcAttitudeMessage::new(1.27, 19, 8, [0.5, 0.5, -0.5, 0.5]),
    ];
    for attitude in expected {
        source.fc_attitude.publish(attitude).unwrap();
    }
    let messages: Vec<_> = expected
        .iter()
        .map(|_| Message::FcAttitude(*downlink.fc_attitude.receive().unwrap().unwrap()))
        .collect();
    assert_eq!(Kind::FcAttitude.link(), Link::Sensor);
    assert_eq!(messages[0].capture_time(), expected[0].timestamp);
    let body = messages[0].encode();
    assert_eq!(body.len(), 64);
    assert!(Message::decode(Kind::FcAttitude, &body[..63]).is_err());
    assert_eq!(ingest(&mut ingress, &messages), 0);
    for attitude in expected {
        assert_eq!(
            Message::FcAttitude(*pilot.receive().unwrap().unwrap()),
            Message::FcAttitude(attitude)
        );
    }
    assert!(pilot.receive().unwrap().is_none());
}

#[test]
fn restarting_single_publisher_preserves_queued_samples_and_accepts_new_sequences() {
    use firefly_pubsub::{
        odom::{VIO_PREDICTION_BUFFER_SIZE, VioPrediction},
        publish::Publisher,
    };
    let node = create_node().unwrap();
    let prefix = prefix("restart");
    let ports = TelemetrySubscribers::open(&node, &prefix).unwrap();
    let topic = format!("{prefix}/VioPrediction");
    let mut delivered = Vec::new();
    let mut drain = || {
        ports
            .drain(Some(Kind::VioPrediction), |message| {
                if let Message::VioPrediction(row) = message {
                    delivered.push(row.sequence);
                }
                Ok(())
            })
            .unwrap();
    };
    for _ in 0..3 {
        let source = Publisher::with_topic_buffer_publishers(
            &node,
            &topic,
            Some(VIO_PREDICTION_BUFFER_SIZE),
            Some(1),
        )
        .unwrap();
        source
            .publish(VioPrediction {
                sequence: 1,
                ..Default::default()
            })
            .unwrap();
        drain();
        source
            .publish(VioPrediction {
                sequence: 2,
                ..Default::default()
            })
            .unwrap();
        drop(source);
        drain();
    }
    assert_eq!(delivered, [1, 2, 1, 2, 1, 2]);
}

#[test]
fn every_uplink_route_roundtrips_through_ipc_and_wire() {
    let node = create_node().unwrap();
    let board = prefix("board");
    let host = prefix("host");
    let board_ports = TelemetrySubscribers::open(&node, &board).unwrap();
    let source = TelemetryPublishers::open(&node, &board).unwrap();
    let monitor = TelemetrySubscribers::open(&node, &host).unwrap();
    let destination = TelemetryPublishers::open(&node, &host).unwrap();
    let expected = vec![
        Message::FcStatus(firefly_pubsub::fc_status::FcStatusMessage {
            timestamp: 12.5,
            sequence: 0,
            mode: 3,
            can_arm: 0,
            can_disarm: 1,
            pad_command_timestamp: 42.,
            tracked_odom_goal: 0.,
        }),
        Message::VioPrediction(firefly_pubsub::odom::VioPrediction {
            timestamp: 12.5,
            sequence: 0,
            position: [1., 2., 3.],
            quat_xyzw: [0., 0., 0., 1.],
            velocity: [4., 5., 6.],
            angular_velocity: [7., 8., 9.],
            posterior_age_s: 0.01,
            has_attitude: 1,
        }),
        Message::Sticks(SticksMessage::default()),
        Message::Odometry(OdomMessage::default()),
        Message::CorrectedOdometry(OdomMessage::default()),
        Message::VioAttitude(AttitudeMessage {
            timestamp: 1.,
            posterior_time: 1.,
            session: 9,
            quat_xyzw: [0., 0., 0., 1.],
            angular_velocity: [0.; 3],
            gyro_bias: [0.; 3],
            stereo_landmarks: 12,
        }),
        Message::Reference(ReferenceMessage::default()),
        Message::PlannerStatus(PlannerStatusMessage::default()),
        Message::Navigation(NavigationMessage::default()),
        Message::LandingTarget(LandingTargetMessage::default()),
        Message::Viz(Box::new(VizMessage::base(
            viz::kind::LINE_STRIP,
            1.,
            "test/lines",
        ))),
        Message::Voxels(Box::new(VoxelMessage::base(
            viz::kind::VOXELS_ADD,
            1.,
            "test/voxels",
        ))),
        Message::Scalar(ScalarMessage::base(1., "landing/runtime")),
        Message::Log(LogMessage::default()),
        Message::Depth({
            let mut image = Box::<firefly_pubsub::camera::DepthImageMessage>::default();
            image.width = 320;
            image.height = 240;
            image.timestamp = 12.5;
            image.data[32_000] = 1.25;
            image
        }),
    ];
    for message in &expected {
        assert_eq!(message.kind().link(), firefly_hil::Link::Actuator);
        source.publish(message.clone()).unwrap();
    }
    let mut writer = FrameWriter::new(Vec::new());
    board_ports
        .drain(None, |message| writer.write_message(&message))
        .unwrap();
    let bytes = writer.into_inner();
    let mut reader = FrameReader::new(bytes.as_slice());
    while let Ok(frame) = reader.read_frame() {
        destination.publish(frame.message).unwrap();
    }
    let mut actual = Vec::new();
    monitor
        .drain(None, |message| {
            actual.push(message);
            Ok(())
        })
        .unwrap();
    assert_eq!(actual, expected);
}
