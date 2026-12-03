mod boot;
mod bus;
mod events;
mod flight;
mod sensing;
mod store;
mod supervisor;
#[cfg(target_os = "linux")]
mod watchdog;

use bus::Bus;
use firefly_flight::FlightState as Mode;
use firefly_mission::hil_lifecycle::{BOARD_ROOT, BOARD_STATE, Session as HilSession};
use firefly_mission::{Phase, Request, read_frame, valid_id, write_frame};
use flight::{Flight, Mission, Receipt, ServiceStop};
use serde_json::{Value, json};
use std::path::Path;
use std::sync::{
    Arc,
    atomic::{AtomicBool, Ordering},
};
use std::{
    fs::{self, File},
    io,
    os::unix::{
        fs::PermissionsExt,
        net::{UnixListener, UnixStream},
    },
    sync::mpsc::{self, Receiver, SyncSender},
    thread,
    time::Duration,
};
use store::{Commit, CommitState, Store};

type Reply = Result<Value, String>;
type Query = (Request, SyncSender<Reply>);

fn overview(r: &Mission, phase: Phase) -> Value {
    json!({"run":r.run,"id":r.id,"phase":phase,"session":r.session,"waypoint":r.waypoint,
        "home":r.home,"flight_number":r.flight_number,"reason":r.reason,"attention":r.attention})
}

struct RunAnnouncement {
    recovered: Option<Receipt>,
}

struct Daemon {
    run: String,
    journal: store::Journal,
    receipts: std::collections::HashMap<String, Receipt>,
    session: Option<u64>,
    flight: Option<Flight>,
    bus: Bus,
    team: u32,
    last_flight: u64,
    last_terminal_stamp: Option<f64>,
    hil_session: Option<HilSession>,
}
impl Daemon {
    fn new(store: Store) -> firefly_error::Result<Self> {
        let store::Recovered {
            session,
            last_flight,
            active,
            mut receipts,
        } = store.recover()?;
        let flight = active.map(Flight::resume);
        if let Some(f) = &flight {
            let receipt = f.receipt();
            store.save(&receipt)?;
            receipts.insert(f.mission.id.clone(), receipt);
        }
        Ok(Self {
            run: store.run.clone(),
            journal: store::Journal::start(store)?,
            receipts,
            session,
            last_flight,
            flight,
            last_terminal_stamp: None,
            bus: Bus::open()?,
            team: firefly_config::game::load()?.team.code(),
            hil_session: (cfg!(target_os = "linux")
                && firefly_config::paths::root() == Path::new(BOARD_ROOT))
            .then(|| HilSession::current(Path::new(BOARD_ROOT), Path::new(BOARD_STATE)))
            .flatten(),
        })
    }
    fn ground(&self) -> firefly_error::Result<f64> {
        use firefly_error::{Error, ErrorKind};
        if self.bus.airframe.within(Duration::from_secs(3)).is_none() {
            return Err(Error::new(
                ErrorKind::Unavailable,
                "waiting for actuator airframe data",
            ));
        }
        let fc =
            self.bus.fc.fresh().ok_or_else(|| {
                Error::new(ErrorKind::Unavailable, "waiting for FC arming checks")
            })?;
        let mode = Mode::from_code(fc.mode)
            .ok_or_else(|| Error::new(ErrorKind::Unavailable, "waiting for FC mode report"))?;
        if mode != Mode::Disarmed {
            return Err(Error::new(
                ErrorKind::Rejected,
                format!("waiting for FC DISARMED, currently {}", mode.name()),
            ));
        }
        if self
            .last_terminal_stamp
            .is_some_and(|end| fc.timestamp <= end)
        {
            return Err(Error::new(
                ErrorKind::Unavailable,
                "waiting for a new disarmed FC report after the previous mission",
            ));
        }
        if !self.bus.down_camera_ready(fc.timestamp) {
            return Err(Error::new(
                ErrorKind::Unavailable,
                "waiting for fresh down-camera frames",
            ));
        }
        Ok(fc.timestamp)
    }
    fn request(&mut self, request: Request) -> io::Result<Reply> {
        let id = match &request {
            Request::Status { id: None } => {
                let ground = self.ground();
                let mode = self
                    .bus
                    .fc
                    .fresh()
                    .and_then(|fc| Mode::from_code(fc.mode))
                    .map(Mode::name);
                return Ok(Ok(
                    json!({"run":self.run,"ready":ground.is_ok() && self.flight.is_none(),"waiting":ground.as_ref().err().map(firefly_error::Error::message),
                "session":self.session,"fc_mode":mode,"planner_ready":self.bus.heartbeat.fresh().is_some(),
                "active":self.flight.as_ref().map(|f|overview(&f.mission, f.phase()))}),
                ));
            }
            Request::Submit { id, .. }
            | Request::Cancel { id }
            | Request::Return { id }
            | Request::Status { id: Some(id) } => id,
        };
        if !valid_id(id) {
            return Ok(Err("invalid mission id".into()));
        }
        let existing = self.receipts.get(id);
        match request {
            Request::Status { .. } => Ok(existing
                .map(|r| overview(&r.mission, r.phase))
                .ok_or_else(|| "unknown mission id".into())),
            Request::Cancel { id } => {
                if let Some(f) = self.flight.as_mut().filter(|f| f.mission.id == id) {
                    if !matches!(f.phase(), Phase::Recover | Phase::NeedsOperator) {
                        f.cancel();
                        self.journal.submit(f.receipt(), Commit::Update)?;
                    }
                    Ok(Ok(overview(&f.mission, f.phase())))
                } else {
                    Ok(existing
                        .map(|r| overview(&r.mission, r.phase))
                        .ok_or_else(|| "unknown mission id".into()))
                }
            }
            Request::Return { id } => {
                let Some(f) = self.flight.as_mut().filter(|f| f.mission.id == id) else {
                    return Ok(Err("mission is not active".into()));
                };
                if !f.request_return() {
                    return Ok(Err("mission has not entered flight".into()));
                }
                Ok(Ok(overview(&f.mission, f.phase())))
            }
            Request::Submit { id, plan } => {
                if let Some(r) = existing {
                    return Ok(if r.mission.plan == plan {
                        Ok(overview(&r.mission, r.phase))
                    } else {
                        Err("mission id already has a different plan".into())
                    });
                }
                if self.flight.is_some() {
                    return Ok(Err("another mission is active".into()));
                }
                if let Err(e) = plan.validate() {
                    return Ok(Err(e.message().to_owned()));
                }
                if !plan.waypoints.is_empty() && self.bus.heartbeat.fresh().is_none() {
                    return Ok(Err("waiting for planner heartbeat".into()));
                }
                let stamp = match self.ground() {
                    Ok(stamp) => stamp,
                    Err(e) => return Ok(Err(e.message().to_owned())),
                };
                let f = Flight::new(Mission {
                    id,
                    plan,
                    session: 0,
                    run: self.run.clone(),
                    home: [0.; 3],
                    home_quaternion: [0., 0., 0., 1.],
                    waypoint: 0,
                    flight_number: None,
                    reason: None,
                    attention: None,
                });
                self.journal.submit(f.receipt(), Commit::Accepted(stamp))?;
                self.session = None;
                let reply = overview(&f.mission, f.phase());
                self.flight = Some(f);
                Ok(Ok(reply))
            }
        }
    }
    fn tick(&mut self) -> firefly_error::Result<()> {
        let Some(f) = &mut self.flight else {
            return Ok(());
        };
        if f.mission.flight_number.is_none()
            && let Some(timestamp) = f.airborne_timestamp(&self.bus)
        {
            self.last_flight += 1;
            f.mission.flight_number = Some(self.last_flight);
            self.journal
                .submit(f.receipt(), Commit::Airborne(timestamp))?;
            return Ok(());
        }
        let before = (f.phase(), f.mission.waypoint);
        let lease = self.bus.landing_active();
        f.tick(&mut self.bus, self.team)?;
        if f.mission.session != 0 {
            self.session = Some(f.mission.session);
        }
        if lease != self.bus.landing_active() {
            events::record(
                &self.bus,
                &f.mission,
                json!({"kind":"activity","enabled":!lease}),
            );
        }
        if before != (f.phase(), f.mission.waypoint) {
            let stamp = self
                .bus
                .fc
                .fresh()
                .map_or_else(|| self.bus.odom.last_stamp(), |fc| fc.timestamp);
            self.journal
                .submit(f.receipt(), Commit::PhaseChanged(stamp))?;
            if f.phase().terminal() {
                self.last_terminal_stamp = Some(stamp);
            }
        }
        if f.phase().terminal() {
            self.bus.lease(false)?;
            self.flight = None;
        }
        Ok(())
    }

    fn serve(
        &mut self,
        requests: &Receiver<Query>,
        stopping: &AtomicBool,
    ) -> firefly_error::Result<()> {
        #[cfg(target_os = "linux")]
        let mut watchdog = watchdog::Watchdog::ready()?;
        let mut pending_reply: Option<(SyncSender<Reply>, Reply)> = None;
        let mut announcement = Some(RunAnnouncement {
            recovered: self.flight.as_ref().map(Flight::receipt),
        });
        while !stopping.load(Ordering::Relaxed) {
            self.bus.pump()?;
            if let Some(fc) = self.bus.fc.fresh().filter(|fc| fc.timestamp.is_finite())
                && let Some(start) = announcement.take()
            {
                let event = json!({"kind":"system_run","run":self.run});
                self.bus
                    .log
                    .event("flight", fc.timestamp, &format!("mission {event}"));
                if let Some(receipt) = start.recovered {
                    events::phase(&self.bus, &receipt, fc.timestamp);
                }
            }
            let mut commits = self.collect_commits()?;
            if commits == CommitState::Idle
                && let Some((reply, value)) = pending_reply.take()
            {
                let _ = reply.send(value);
            }
            if commits == CommitState::Idle
                && let Ok((request, reply)) = requests.try_recv()
            {
                let value = self.request(request)?;
                commits = self.journal.state();
                if commits == CommitState::Idle {
                    let _ = reply.send(value);
                } else {
                    pending_reply = Some((reply, value));
                }
            }
            if pending_reply.is_none() && commits != CommitState::WritingIdentity {
                self.tick()?;
            }
            #[cfg(target_os = "linux")]
            if let Some(watchdog) = &mut watchdog {
                watchdog.completed_iteration()?;
            }
            thread::sleep(Duration::from_millis(20));
        }
        self.stop(|| {
            #[cfg(target_os = "linux")]
            if let Some(watchdog) = &mut watchdog
                && let Err(error) = watchdog.waiting_for_pad_ground()
            {
                eprintln!("firefly-daemon: could not report Pad stop progress to systemd: {error}");
            }
        })
    }

    fn collect_commits(&mut self) -> io::Result<CommitState> {
        while let Some((receipt, commit)) = self.journal.poll()? {
            match commit {
                Commit::Accepted(stamp) => events::start(&self.bus, &receipt, self.team, stamp),
                Commit::Airborne(stamp) => events::record_at(
                    &self.bus,
                    &receipt.mission,
                    stamp,
                    json!({"kind":"airborne"}),
                ),
                Commit::PhaseChanged(stamp) => events::phase(&self.bus, &receipt, stamp),
                Commit::Update => {}
            }
            self.receipts.insert(receipt.mission.id.clone(), receipt);
        }
        Ok(self.journal.state())
    }

    fn stop(&mut self, mut waiting_for_pad_ground: impl FnMut()) -> firefly_error::Result<()> {
        self.bus.pump()?;
        if !self.finish_requested_hil_stop()?
            && let Some(f) = &mut self.flight
        {
            let before = f.phase();
            let stop = f.prepare_stop(&self.bus);
            if f.phase() != before {
                self.journal.submit(
                    f.receipt(),
                    Commit::PhaseChanged(
                        self.bus
                            .fc
                            .fresh()
                            .map_or_else(|| self.bus.odom.last_stamp(), |fc| fc.timestamp),
                    ),
                )?;
            }
            while self.flight.is_some() {
                self.bus.pump()?;
                self.collect_commits()?;
                if self.finish_requested_hil_stop()? {
                    break;
                }
                if stop == ServiceStop::PadGround
                    && let Some(flight) = &mut self.flight
                {
                    flight.await_stop_ground();
                }
                self.tick()?;
                let Some(flight) = &self.flight else { break };
                if stop.complete(flight, &self.bus) {
                    if matches!(stop, ServiceStop::Ordinary { .. })
                        && self
                            .bus
                            .fc
                            .fresh()
                            .is_none_or(|fc| fc.mode != Mode::Land.code())
                    {
                        eprintln!(
                            "firefly-daemon: ordinary mission stop reached its deadline before LAND"
                        );
                    }
                    break;
                }
                if stop == ServiceStop::PadGround {
                    waiting_for_pad_ground();
                }
                thread::sleep(Duration::from_millis(20));
            }
        }
        while self.collect_commits()? != CommitState::Idle {
            thread::sleep(Duration::from_millis(5));
        }
        Ok(())
    }

    fn finish_requested_hil_stop(&mut self) -> firefly_error::Result<bool> {
        if !self.hil_session.is_some_and(|session| {
            session.stop_requested(Path::new(BOARD_ROOT), Path::new(BOARD_STATE))
        }) {
            return Ok(false);
        }
        if let Some(flight) = &mut self.flight {
            flight.finish_hil();
            let stamp = self
                .bus
                .fc
                .fresh()
                .map_or_else(|| self.bus.odom.last_stamp(), |fc| fc.timestamp);
            self.journal
                .submit(flight.receipt(), Commit::PhaseChanged(stamp))?;
            self.bus.lease(false)?;
            self.flight = None;
        }
        Ok(true)
    }
}

fn client(stream: &UnixStream, tx: &SyncSender<Query>) -> io::Result<()> {
    let timeout = Some(Duration::from_secs(2));
    stream.set_read_timeout(timeout)?;
    stream.set_write_timeout(timeout)?;
    let reply = (|| {
        let request = read_frame(stream).map_err(|e| e.to_string())?;
        let (send, recv) = mpsc::sync_channel(1);
        tx.try_send((request, send)).map_err(|e| e.to_string())?;
        recv.recv_timeout(Duration::from_secs(4))
            .map_err(|e| e.to_string())?
    })();
    write_frame(stream, &reply)
}

/// 管理机载任务服务
#[derive(usage_rs::Cli)]
#[usage(bin = "firefly-daemon")]
struct Arguments {}

fn main() -> std::process::ExitCode {
    firefly_error::report("firefly-daemon", run_app())
}

fn run_app() -> firefly_error::Result<()> {
    Arguments::parse();
    iceoryx2::prelude::set_log_level(iceoryx2::prelude::LogLevel::Error);
    let dir = firefly_mission::runtime_dir();
    fs::create_dir_all(&dir)?;
    let lock = File::options()
        .create(true)
        .truncate(false)
        .write(true)
        .open(dir.join("mission.lock"))?;
    lock.try_lock().map_err(|e| {
        firefly_error::Error::from(e)
            .with_operation("lock mission service")
            .with_context("directory", dir.display())
    })?;
    let missions = firefly_config::paths::root().join("state/missions");
    let mut daemon = Daemon::new(Store::open(&missions, boot::run_id()?)?)?;
    let path = firefly_mission::socket_path();
    match fs::remove_file(&path) {
        Ok(()) => (),
        Err(e) if e.kind() == io::ErrorKind::NotFound => (),
        Err(e) => return Err(e.into()),
    }
    let mask = nix::sys::stat::umask(nix::sys::stat::Mode::from_bits_truncate(0o077));
    let listener = UnixListener::bind(&path);
    nix::sys::stat::umask(mask);
    let listener = listener?;
    fs::set_permissions(&path, fs::Permissions::from_mode(0o600))?;
    let stopping = Arc::new(AtomicBool::new(false));
    for signal in [signal_hook::consts::SIGINT, signal_hook::consts::SIGTERM] {
        signal_hook::flag::register(signal, Arc::clone(&stopping))?;
    }
    let (tx, rx) = mpsc::sync_channel(8);
    // Each worker serves at most one local client. A stalled socket cannot block flight control.
    for _ in 0..4 {
        let listener = listener.try_clone()?;
        let tx = tx.clone();
        thread::spawn(move || {
            for stream in listener.incoming().flatten() {
                let _ = client(&stream, &tx);
            }
        });
    }
    let result = daemon.serve(&rx, &stopping);
    let cleanup = fs::remove_file(&path);
    result?;
    cleanup.map_err(|e| {
        firefly_error::Error::from(e)
            .with_operation("remove mission socket")
            .with_context("path", path.display())
    })
}
