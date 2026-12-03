mod timing;

use std::fs::OpenOptions;
use std::io::ErrorKind;
use std::sync::atomic::{AtomicBool, Ordering};
use std::time::{Duration, Instant};

use firefly_hil::frame::FrameReader;
use firefly_hil::gadget::{HEARTBEAT_SOCKET, endpoint_file_at};
use firefly_hil::ingress::SensorIngress;
use firefly_pubsub::node::create_node;
use iceoryx2_bb_posix::signal::{FetchableSignal, SignalGuard, SignalHandler};
use nix::fcntl::{FcntlArg, OFlag, fcntl};

const HIL_INSTANCE: &str = "hil";
/// 下行端点在功能内的序号（第一个数据端点）。
const DOWNLINK_ENDPOINT: usize = 0;
/// 无数据轮询间隔；比 1ms 小，减少 IMU 到达的额外驻留。
const POLL: Duration = Duration::from_micros(200);
const HOST_HEARTBEAT: Duration = Duration::from_millis(500);

static RUNNING: AtomicBool = AtomicBool::new(true);

fn open_downlink() -> firefly_error::Result<timing::Endpoint<std::fs::File>> {
    let path = endpoint_file_at(HIL_INSTANCE, DOWNLINK_ENDPOINT)?;
    let file = OpenOptions::new().read(true).open(&path)?;
    let flags =
        OFlag::from_bits_truncate(fcntl(&file, FcntlArg::F_GETFL).map_err(std::io::Error::from)?);
    fcntl(&file, FcntlArg::F_SETFL(flags | OFlag::O_NONBLOCK)).map_err(std::io::Error::from)?;
    log::info!("HIL 传感器端点 {}", path.display());
    Ok(timing::Endpoint::new(file))
}

pub fn run() -> firefly_error::Result<()> {
    firefly_observability::with_background_logging(Some("camera"), forward)
}

fn forward() -> firefly_error::Result<()> {
    let _guard: SignalGuard = SignalHandler::register_multiple_signals(
        &vec![FetchableSignal::Interrupt, FetchableSignal::Terminate],
        &|_signal| RUNNING.store(false, Ordering::Relaxed),
    )
    .map_err(|e| {
        firefly_error::Error::caused_by(
            firefly_error::ErrorKind::Internal,
            "register shutdown signals",
            e,
        )
    })?;
    let node = create_node()?;
    let mut ingress = SensorIngress::open(&node, "Firefly")?;
    let mut reader = FrameReader::new(open_downlink()?);
    let mut timings = timing::Window::new();
    let requests = mission_worker()?;
    let mut last_heartbeat = Instant::now();
    let heartbeat = std::os::unix::net::UnixDatagram::unbound()?;
    heartbeat.set_nonblocking(true)?;
    let mut imu_published = 0_u64;
    let mut last_imu_log = Instant::now();
    while RUNNING.load(Ordering::Relaxed) {
        match reader.read_raw() {
            Ok((header, body)) => {
                let received = Instant::now();
                let read = reader.get_mut().take_times();
                if last_imu_log.elapsed() >= Duration::from_secs(1) {
                    log::debug!("camera --hil 已发布 IMU {imu_published} 条");
                    last_imu_log = Instant::now();
                }
                if last_heartbeat.elapsed() >= HOST_HEARTBEAT {
                    match heartbeat.send_to(&[1], HEARTBEAT_SOCKET) {
                        Ok(_) => {}
                        // A queued pulse already represents activity. A restarting watchdog
                        // gets a new socket and a full grace period.
                        Err(e)
                            if matches!(
                                e.kind(),
                                ErrorKind::WouldBlock
                                    | ErrorKind::NotFound
                                    | ErrorKind::ConnectionRefused
                                    | ErrorKind::Interrupted
                            ) => {}
                        Err(e) => return Err(e.into()),
                    }
                    last_heartbeat = Instant::now();
                }
                let published = if header.kind == firefly_hil::protocol::Kind::MissionRequest {
                    if let firefly_hil::protocol::Message::MissionRequest(id, bytes) =
                        firefly_hil::protocol::Message::decode(header.kind, &body)?
                        && let Err(e) = requests.try_send((id, bytes))
                    {
                        log::warn!("HIL mission queue: {e}");
                    }
                    0
                } else {
                    ingress.accept_raw(header, &body)?
                };
                imu_published += published as u64;
                timings.record(&ingress, header, published, read, received)?;
            }
            Err(error) if firefly_hil::frame::is_retryable(&error) => std::thread::sleep(POLL),
            Err(error) if error.kind() == ErrorKind::UnexpectedEof => {
                log::error!("HIL 传感器端点关闭");
                break;
            }
            Err(error) => return Err(error.into()),
        }
    }
    log::info!("camera --hil 退出");
    Ok(())
}

fn mission_worker() -> std::io::Result<std::sync::mpsc::SyncSender<(u64, Vec<u8>)>> {
    let (requests, jobs) = std::sync::mpsc::sync_channel::<(u64, Vec<u8>)>(4);
    let replies = std::os::unix::net::UnixDatagram::unbound()?;
    let destination = firefly_mission::runtime_dir().join("hil-replies.sock");
    std::thread::Builder::new()
        .name("hil-mission".into())
        .spawn(move || {
            let mut archive = None;
            for (id, bytes) in jobs {
                let reply = if let Ok(query) =
                    serde_json::from_slice::<firefly_archive::transfer::Query>(&bytes)
                {
                    let result = (|| -> std::io::Result<_> {
                        let run = match &archive {
                            Some(run) => run,
                            None => archive.insert(firefly_archive::Run::board()?),
                        };
                        firefly_archive::transfer::reply(run, query)
                    })();
                    result.map_err(|e| e.to_string())
                } else {
                    serde_json::from_slice(&bytes)
                        .map_err(|e| e.to_string())
                        .and_then(|request| {
                            firefly_mission::call(&request).map_err(|e| {
                                if e.kind() == firefly_error::ErrorKind::Rejected {
                                    e.message().to_owned()
                                } else {
                                    e.to_string()
                                }
                            })
                        })
                };
                if let Ok(mut body) = serde_json::to_vec(&reply) {
                    if body.len() > firefly_hil::protocol::MISSION_BODY_MAX {
                        body = br#"{"Err":"HIL reply exceeds frame budget"}"#.to_vec();
                    }
                    let mut packet = id.to_le_bytes().to_vec();
                    packet.extend(body);
                    if let Err(e) = replies.send_to(&packet, &destination) {
                        log::warn!("HIL mission response: {e}");
                    }
                }
            }
        })?;
    Ok(requests)
}
