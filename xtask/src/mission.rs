use firefly_archive::{Run, output::Output};
use firefly_error::{Error, ErrorKind};
use firefly_mission::{Phase, Plan, Request, call_at};
use nix::{
    sys::signal::{Signal, kill},
    unistd::Pid,
};
use serde_json::{Value, json};
use std::{
    collections::BTreeSet,
    fs,
    io::{self, BufRead, BufReader},
    path::{Path, PathBuf},
    process::{Child, Command, Stdio},
    sync::{
        Arc,
        atomic::{AtomicBool, Ordering},
        mpsc,
    },
    thread,
    time::{Duration, Instant, SystemTime, UNIX_EPOCH},
};

struct Stack {
    children: Vec<Child>,
    stopped: Arc<AtomicBool>,
    run: Run,
    output: Vec<Output>,
    start: SystemTime,
    pids: BTreeSet<u32>,
}

impl Stack {
    fn new(root: &Path, source: &str) -> io::Result<Self> {
        let run = Run::create_at(root, source)?;
        eprintln!("archive: {}", run.path().display());
        Ok(Self {
            children: Vec::new(),
            stopped: Arc::default(),
            run,
            output: Vec::new(),
            start: SystemTime::now(),
            pids: BTreeSet::new(),
        })
    }
    fn spawn(&mut self, mut cmd: Command, ready: Option<mpsc::Sender<PathBuf>>) -> io::Result<()> {
        let source = Path::new(cmd.get_program())
            .file_name()
            .and_then(|s| s.to_str())
            .ok_or_else(|| io::Error::other("missing child process name"))?;
        let output = Output::new(self.run.clone(), source)?;
        let mut child = cmd
            .env("FIREFLY_RUN_DIR", self.run.path())
            .stdout(Stdio::piped())
            .stderr(Stdio::piped())
            .spawn()?;
        self.pids.insert(child.id());
        if let Some(ready) = ready {
            let pid = child.id();
            let stdout = child.stdout.take().expect("piped recorder stdout");
            let tee = output.clone();
            thread::spawn(move || {
                for line in BufReader::new(stdout).lines().map_while(Result::ok) {
                    tee.line(pid, "stdout", line.as_bytes());
                    if let Some(path) = line.strip_prefix("recording: ") {
                        let _ = ready.send(PathBuf::from(path));
                    }
                }
            });
        }
        output.attach(&mut child);
        self.children.push(child);
        self.output.push(output);
        Ok(())
    }
    fn launch(&mut self, cmd: Command) -> io::Result<()> {
        self.spawn(cmd, None)
    }
    fn healthy(&mut self) -> io::Result<()> {
        if self.stopped.load(Ordering::Relaxed) {
            return Err(io::Error::other("run interrupted"));
        }
        for child in &mut self.children {
            if let Some(status) = child.try_wait()? {
                return Err(io::Error::other(format!(
                    "child {} exited {status}",
                    child.id()
                )));
            }
        }
        Ok(())
    }
    fn wait(
        &mut self,
        limit: Duration,
        mut sample: impl FnMut() -> firefly_error::Result<bool>,
    ) -> firefly_error::Result<()> {
        let start = Instant::now();
        loop {
            self.healthy()?;
            if sample()? {
                return Ok(());
            }
            if start.elapsed() >= limit {
                return Err(Error::new(
                    ErrorKind::Timeout,
                    "mission client deadline exceeded",
                ));
            }
            thread::sleep(Duration::from_millis(200));
        }
    }
    fn wait_ready(
        &mut self,
        limit: Duration,
        needs_planner: bool,
        mut status: impl FnMut() -> firefly_error::Result<Value>,
    ) -> firefly_error::Result<()> {
        let mut reason = String::new();
        self.wait(limit, || {
            let flag = |reply: &Value, field: &'static str| {
                reply[field].as_bool().ok_or_else(|| {
                    Error::new(ErrorKind::InvalidData, "expected boolean in mission status")
                        .with_context("field", field)
                })
            };
            reason = match status() {
                Err(error)
                    if matches!(
                        error.kind(),
                        ErrorKind::NotFound
                            | ErrorKind::Unavailable
                            | ErrorKind::Interrupted
                            | ErrorKind::Timeout
                    ) =>
                {
                    error.to_string()
                }
                Err(error) => return Err(error),
                Ok(s) if !flag(&s, "ready")? => {
                    if let Some(id) = s["active"]["id"].as_str() {
                        format!("mission {id} is active")
                    } else {
                        s["waiting"]
                            .as_str()
                            .unwrap_or("mission service not ready")
                            .to_owned()
                    }
                }
                Ok(s) if needs_planner && !flag(&s, "planner_ready")? => {
                    "waiting for planner heartbeat".into()
                }
                Ok(_) => return Ok(true),
            };
            Ok(false)
        })
        .map_err(|error| {
            if error.kind() == ErrorKind::Timeout {
                error.with_context("waiting", reason)
            } else {
                error
            }
        })
    }
    fn board_snapshot(
        &mut self,
        socket: &Path,
    ) -> io::Result<Option<firefly_archive::transfer::Snapshot>> {
        let mut start = None;
        let mut reason = String::new();
        let ready = self.wait(Duration::from_secs(15), || {
            match super::board_logs::snapshot(socket) {
                Ok(snapshot) => start = Some(snapshot),
                Err(error) => reason = error.to_string(),
            }
            Ok(start.is_some())
        });
        if let Err(error) = ready {
            self.run.gap(
                "board",
                &format!("HIL start cursor unavailable: {reason} ({error})"),
            )?;
        }
        Ok(start)
    }
    fn shutdown(&mut self) -> Vec<String> {
        let mut errors = Vec::new();
        while let Some(mut child) = self.children.pop() {
            let _ = kill(Pid::from_raw(child.id() as i32), Signal::SIGINT);
            let start = Instant::now();
            loop {
                match child.try_wait() {
                    Ok(Some(status)) => {
                        use std::os::unix::process::ExitStatusExt;
                        if !status.success() && status.signal() != Some(2) {
                            errors.push(format!("child {} exited {status}", child.id()));
                        }
                        break;
                    }
                    Ok(None) if start.elapsed() < Duration::from_secs(20) => {
                        thread::sleep(Duration::from_millis(50));
                    }
                    _ => {
                        errors.push(format!("forced shutdown of {}", child.id()));
                        let _ = child.kill();
                        let _ = child.wait();
                        break;
                    }
                }
            }
        }
        for output in self.output.drain(..) {
            if let Err(error) = output.finish() {
                errors.push(error.to_string());
            }
        }
        let pids = std::mem::take(&mut self.pids);
        if let Err(error) = firefly_archive::host::system(&self.run, self.start, &pids) {
            eprintln!("host system log: {error}");
            if let Err(error) = self.run.gap("system-host", &error.to_string()) {
                errors.push(error.to_string());
            }
        }
        errors
    }
}
impl Drop for Stack {
    fn drop(&mut self) {
        self.shutdown();
    }
}

fn record(stack: &mut Stack, release: &Path) -> firefly_error::Result<PathBuf> {
    let (tx, rx) = mpsc::channel();
    stack.spawn(program(release.join("mimir"), &[]), Some(tx))?;
    let path = rx.recv_timeout(Duration::from_secs(15)).map_err(|e| {
        let kind = match e {
            mpsc::RecvTimeoutError::Timeout => ErrorKind::Timeout,
            mpsc::RecvTimeoutError::Disconnected => ErrorKind::Unavailable,
        };
        Error::caused_by(kind, "wait for recording path", e)
    })?;
    if path != stack.run.path() {
        return Err(Error::new(
            ErrorKind::InvalidData,
            "Mimir opened a different run archive",
        ));
    }
    Ok(path)
}

fn launch_stack(
    stack: &mut Stack,
    release: &Path,
    python: &Path,
    prefix: &Path,
    hil: bool,
    plans: &[Plan],
    seed: u64,
) -> io::Result<()> {
    let navigates = plans.iter().any(|plan| !plan.waypoints.is_empty());
    let entry = format!(
        "from firefly_sim.main import cli; raise SystemExit(cli(publish_plant_state=False, seed={seed}))"
    );
    let mut sim = program(python, &["-c", &entry, "--no-trace"]);
    if navigates {
        sim.args(["--config", "configs/sim-mission.toml"]);
    }
    stack.launch(sim)?;
    stack.launch(program(release.join("render"), &[]))?;
    stack.launch(program(
        release.join("fc"),
        if hil {
            &["--config", "configs/fc-hil.toml"][..]
        } else {
            &[]
        },
    ))?;
    if hil {
        stack.launch(program(release.join("hil"), &[]))?;
    } else {
        fs::copy(release.join("ffctl"), prefix.join("bin/ffctl"))?;
        let mut supervisor = program(prefix.join("bin/ffctl"), &["process", "supervise"]);
        supervisor.current_dir(prefix);
        stack.launch(supervisor)?;
        stack.launch(program(release.join("pilot"), &["--simulation"]))?;
        stack.launch(program(release.join("landing"), &["--simulation"]))?;
        if navigates {
            stack.launch(program(release.join("traj"), &[]))?;
            let high = plans
                .iter()
                .flat_map(|p| &p.waypoints)
                .any(|w| w.offset[2] > 2.0);
            let mut planner = program(release.join("planner"), &[]);
            if high {
                planner.args(["--config", "configs/planner-cuboid-sil.toml"]);
            }
            stack.launch(planner)?;
        }
        stack.launch(program(prefix.join("bin/firefly-daemon"), &[]))?;
    }
    Ok(())
}

fn fly(
    stack: &mut Stack,
    socket: &Path,
    plans: Vec<Plan>,
    nonce: u128,
    expected: &mut Vec<String>,
) -> firefly_error::Result<()> {
    for (i, plan) in plans.into_iter().enumerate() {
        stack.wait_ready(Duration::from_secs(90), !plan.waypoints.is_empty(), || {
            call_at(socket, &Request::Status { id: None })
        })?;
        let id = format!("session-{nonce}-{}", i + 1);
        expected.push(id.clone());
        let limit = Duration::from_secs_f64(
            (plan.hover_seconds + 150.) * (plan.waypoints.len() + 3) as f64,
        );
        call_at(
            socket,
            &Request::Submit {
                id: id.clone(),
                plan,
            },
        )?;
        let result = stack.wait(limit, || {
            let receipt = call_at(
                socket,
                &Request::Status {
                    id: Some(id.clone()),
                },
            )?;
            let phase = serde_json::from_value::<Phase>(receipt["phase"].clone())
                .map_err(|e| Error::caused_by(ErrorKind::InvalidData, "decode mission phase", e))?;
            match phase {
                Phase::Complete => Ok(true),
                Phase::Interrupted | Phase::NeedsOperator => {
                    Err(Error::new(ErrorKind::Rejected, receipt.to_string()))
                }
                _ => Ok(false),
            }
        });
        if result.is_err() {
            let _ = call_at(socket, &Request::Cancel { id });
        }
        result?;
    }
    thread::sleep(Duration::from_secs(1));
    Ok(())
}

fn claim_environment(root: &Path) -> firefly_error::Result<fs::File> {
    fs::create_dir_all(root.join("logs"))?;
    let lock = fs::File::options()
        .write(true)
        .create(true)
        .truncate(false)
        .open(root.join("logs/run.lock"))?;
    lock.try_lock()
        .map_err(|e| Error::from(e).with_operation("claim simulation environment"))?;
    let occupied = xtask::processes::active(root)?;
    if !occupied.is_empty() {
        return Err(Error::new(
            ErrorKind::Unavailable,
            format!("repository flight processes already running: {occupied:?}"),
        ));
    }
    Ok(lock)
}

fn install_daemon(root: &Path, prefix: &Path) -> io::Result<PathBuf> {
    fs::create_dir(prefix.join("bin"))?;
    fs::create_dir(prefix.join("configs"))?;
    std::os::unix::fs::symlink(root.join("logs"), prefix.join("logs"))?;
    for entry in fs::read_dir(root.join("configs"))? {
        let entry = entry?;
        if entry.file_name() != "processes.toml" {
            std::os::unix::fs::symlink(
                entry.path(),
                prefix.join("configs").join(entry.file_name()),
            )?;
        }
    }
    fs::copy(
        root.join("configs/processes-sil.toml"),
        prefix.join("configs/processes.toml"),
    )?;
    fs::copy(
        root.join("target/release/firefly-daemon"),
        prefix.join("bin/firefly-daemon"),
    )?;
    for binary in ["firefly-rootslam", "depth"] {
        std::os::unix::fs::symlink(
            root.join("target/release").join(binary),
            prefix.join("bin").join(binary),
        )?;
    }
    Ok(firefly_mission::runtime_dir_for(prefix).join("mission.sock"))
}

fn program(path: impl AsRef<Path>, args: &[&str]) -> Command {
    let mut cmd = Command::new(path.as_ref());
    cmd.current_dir(super::target::workspace_root()).args(args);
    cmd
}

#[cfg(any(target_os = "macos", test))]
fn console_locked(
    users: &[Value],
    root_lock: Option<bool>,
) -> std::result::Result<bool, &'static str> {
    let mut active = users.iter().filter(|user| {
        user["kCGSSessionOnConsoleKey"] == true && user["kCGSessionLoginDoneKey"] == true
    });
    let session = active
        .next()
        .ok_or("no logged-in GUI session on the local console")?;
    if active.next().is_some() {
        return Err("multiple logged-in GUI sessions claim the local console");
    }
    let screen_lock = session["CGSSessionScreenIsLocked"].as_bool();
    if screen_lock == Some(true) || root_lock == Some(true) {
        return Ok(true);
    }
    screen_lock
        .or(root_lock)
        .ok_or("IORegistry did not report the console lock state")
}

#[cfg(target_os = "macos")]
fn require_unlocked_console() -> firefly_error::Result<()> {
    use std::io::Write;

    let unknown = |reason: &str| {
        Error::new(
            ErrorKind::Unavailable,
            "cannot determine the macOS console lock state",
        )
        .with_context("reason", reason)
    };
    let ioreg = Command::new("/usr/sbin/ioreg")
        .args(["-n", "Root", "-d", "1", "-a"])
        .output()
        .map_err(|e| unknown(&format!("ioreg: {e}")))?;
    if !ioreg.status.success() {
        return Err(unknown(&format!(
            "ioreg {}: {}",
            ioreg.status,
            String::from_utf8_lossy(&ioreg.stderr).trim()
        )));
    }
    let extract = |key: &str, format: &str| -> io::Result<std::process::Output> {
        let mut child = Command::new("/usr/bin/plutil")
            .args(["-extract", key, format, "-o", "-", "-"])
            .stdin(Stdio::piped())
            .stdout(Stdio::piped())
            .stderr(Stdio::piped())
            .spawn()?;
        child
            .stdin
            .take()
            .ok_or_else(|| io::Error::other("plutil stdin missing"))?
            .write_all(&ioreg.stdout)?;
        child.wait_with_output()
    };
    let users = extract("IOConsoleUsers", "json")
        .map_err(|e| unknown(&format!("plutil IOConsoleUsers: {e}")))?;
    if !users.status.success() {
        return Err(unknown(&format!(
            "plutil IOConsoleUsers {}: {}{}",
            users.status,
            String::from_utf8_lossy(&users.stdout).trim(),
            String::from_utf8_lossy(&users.stderr).trim()
        )));
    }
    let users: Vec<Value> = serde_json::from_slice(&users.stdout)
        .map_err(|e| unknown(&format!("decode IOConsoleUsers: {e}")))?;
    let root = extract("IOConsoleLocked", "raw")
        .map_err(|e| unknown(&format!("plutil IOConsoleLocked: {e}")))?;
    let root_lock = root
        .status
        .success()
        .then(|| {
            String::from_utf8_lossy(&root.stdout)
                .trim()
                .parse::<bool>()
                .ok()
        })
        .flatten();
    if console_locked(&users, root_lock).map_err(unknown)? {
        return Err(Error::new(
            ErrorKind::Unavailable,
            "macOS console is locked; SIL/HIL was skipped",
        ));
    }
    Ok(())
}

pub fn run(hil: bool, paths: &[PathBuf], seed: u64) -> firefly_error::Result<()> {
    #[cfg(target_os = "macos")]
    require_unlocked_console()?;
    let root = super::target::workspace_root();
    std::env::set_current_dir(&root)?;
    let mut plans = Vec::with_capacity(paths.len());
    for path in paths {
        plans.push(Plan::load(path)?);
    }
    let release = root.join("target/release");
    let verifier = release.join("firefly-verify");
    if !verifier.is_file() {
        return Err(Error::new(
            ErrorKind::NotFound,
            "missing firefly-verify; build the host tools with cargo xtask release",
        ));
    }
    let _lock = claim_environment(&root)?;
    let mut stack = Stack::new(&root, if hil { "hil" } else { "sil" })?;
    let python = root.join(".venv/bin/python");
    if hil
        && !program(release.join("hil"), &["--check"])
            .status()?
            .success()
    {
        return Err(Error::new(ErrorKind::Unavailable, "USB HIL is unavailable"));
    }
    let prefix = tempfile::Builder::new()
        .prefix("sil-")
        .tempdir_in(root.join("target"))?;
    let socket = if hil {
        firefly_mission::runtime_dir().join("hil-mission.sock")
    } else {
        install_daemon(&root, prefix.path())?
    };
    for signal in [signal_hook::consts::SIGINT, signal_hook::consts::SIGTERM] {
        signal_hook::flag::register(signal, stack.stopped.clone())?;
    }
    let path = record(&mut stack, &release)?;
    launch_stack(
        &mut stack,
        &release,
        &python,
        prefix.path(),
        hil,
        &plans,
        seed,
    )?;
    let board_start = if hil {
        stack.board_snapshot(&socket)?
    } else {
        None
    };
    let nonce = SystemTime::now()
        .duration_since(UNIX_EPOCH)
        .map_err(|e| {
            Error::caused_by(
                ErrorKind::InvalidData,
                "system clock precedes Unix epoch",
                e,
            )
        })?
        .as_nanos();
    let mut expected = Vec::new();
    let mission = fly(&mut stack, &socket, plans, nonce, &mut expected);
    if let Some(start) = board_start
        && let Err(error) = super::board_logs::collect(&stack.run, &socket, &start)
    {
        stack
            .run
            .gap("board", &format!("HIL log download interrupted: {error}"))?;
    }
    let cleanup = stack.shutdown();
    let score = Command::new(verifier)
        .arg(&path)
        .args(["--transport", if hil { "hil" } else { "sil" }])
        .output()?;
    let report: Value = serde_json::from_slice(&score.stdout).map_err(|e| {
        Error::caused_by(ErrorKind::InvalidData, "decode verifier report", e)
            .with_context("stderr", String::from_utf8_lossy(&score.stderr))
    })?;
    let ids: Vec<_> = report["metrics"]["flights"]
        .as_array()
        .into_iter()
        .flatten()
        .filter_map(|f| f["mission_id"].as_str())
        .collect();
    println!(
        "{}",
        json!({"commands_completed":mission.is_ok(),"cleanup_errors":cleanup,"recording":path,"verification":report})
    );
    mission?;
    if !cleanup.is_empty() || !score.status.success() || ids != expected {
        return Err(Error::new(
            ErrorKind::InvalidData,
            "mission or recording acceptance failed",
        ));
    }
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn mac_console_gate_requires_a_known_unlocked_local_session() {
        let active = |locked: Option<bool>| {
            json!({
                "kCGSSessionOnConsoleKey": true,
                "kCGSessionLoginDoneKey": true,
                "CGSSessionScreenIsLocked": locked,
            })
        };
        assert_eq!(console_locked(&[active(Some(true))], None), Ok(true));
        assert_eq!(console_locked(&[active(Some(false))], None), Ok(false));
        assert_eq!(console_locked(&[active(Some(false))], Some(true)), Ok(true));
        assert_eq!(console_locked(&[active(None)], Some(false)), Ok(false));
        assert!(console_locked(&[active(None)], None).is_err());
        assert!(console_locked(&[], Some(false)).is_err());
        assert!(console_locked(&[active(None), active(None)], Some(false)).is_err());
    }

    #[test]
    fn readiness_retries_and_reports_the_latest_blocker() {
        let dir =
            tempfile::tempdir_in(super::super::target::workspace_root().join("target")).unwrap();
        let mut stack = Stack::new(dir.path(), "readiness-test").unwrap();
        let offline = || Error::new(ErrorKind::Unavailable, "socket unavailable");
        let grounded = json!({"ready":true, "planner_ready":false});
        let mut replies = [Err(offline()), Ok(grounded.clone())].into_iter();
        stack
            .wait_ready(Duration::from_secs(2), false, || replies.next().unwrap())
            .unwrap();
        assert!(replies.next().is_none());

        for kind in [
            ErrorKind::PermissionDenied,
            ErrorKind::InvalidData,
            ErrorKind::Rejected,
        ] {
            let original = Error::new(kind, "status failed").with_context("socket", "mission.sock");
            let mut replies = [Err(original.clone())].into_iter();
            let error = stack
                .wait_ready(Duration::from_secs(2), false, || replies.next().unwrap())
                .unwrap_err();
            assert_eq!(error.kind(), kind);
            assert_eq!(error.to_string(), original.to_string());
        }
        for reply in [
            json!({}),
            json!({"ready":"yes"}),
            json!({"ready":true,"planner_ready":null}),
        ] {
            let error = stack
                .wait_ready(Duration::ZERO, true, || Ok(reply.clone()))
                .unwrap_err();
            assert_eq!(error.kind(), ErrorKind::InvalidData);
        }

        for (reply, expected) in [
            (Err(offline()), "socket unavailable"),
            (
                Ok(json!({"ready":false, "waiting":"waiting for odometry"})),
                "waiting for odometry",
            ),
            (
                Ok(json!({"ready":false, "active":{"id":"survey"}})),
                "mission survey is active",
            ),
            (Ok(grounded), "waiting for planner heartbeat"),
        ] {
            let error = stack
                .wait_ready(Duration::ZERO, true, || reply.clone())
                .unwrap_err();
            assert_eq!(error.kind(), ErrorKind::Timeout);
            assert!(error.to_string().contains(expected), "{error}");
        }
    }

    #[test]
    #[ignore = "requires release SIL stack, GPU and scene assets"]
    fn daemon_restart_preserves_receipts_and_recovers_airborne_mission() {
        let root = super::super::target::workspace_root();
        let _lock = claim_environment(&root).unwrap();
        let release = root.join("target/release");
        let prefix = tempfile::Builder::new()
            .prefix("sil-")
            .tempdir_in(root.join("target"))
            .unwrap();
        let socket = install_daemon(&root, prefix.path()).unwrap();
        let binary = prefix.path().join("bin/firefly-daemon");
        let mut stack = Stack::new(&root, "sil-test").unwrap();
        let path = record(&mut stack, &release).unwrap();
        let status = || call_at(&socket, &Request::Status { id: None });
        stack.launch(program(&binary, &[])).unwrap();
        stack
            .wait(Duration::from_secs(10), || Ok(status().is_ok()))
            .unwrap();
        let cold = status().unwrap();
        assert_eq!(cold["ready"], false);
        let plan = Plan {
            altitude: 0.8,
            hover_seconds: 20.,
            precision_land: false,
            return_offset: [0.; 2],
            pad_hold: [0., 0., 1.],
            waypoints: vec![],
        };
        let submit = || {
            call_at(
                &socket,
                &Request::Submit {
                    id: "restart-test".into(),
                    plan: plan.clone(),
                },
            )
        };
        assert!(submit().is_err());
        assert!(!program(&binary, &[]).status().unwrap().success());
        let mut cold_child = stack.children.pop().unwrap();
        cold_child.kill().unwrap();
        cold_child.wait().unwrap();
        launch_stack(
            &mut stack,
            &release,
            &root.join(".venv/bin/python"),
            prefix.path(),
            false,
            std::slice::from_ref(&plan),
            42,
        )
        .unwrap();
        stack
            .wait(Duration::from_secs(90), || {
                Ok(status().is_ok_and(|s| s["ready"] == true))
            })
            .unwrap();
        let receipt = submit().unwrap();
        assert_eq!(receipt["run"], cold["run"]);
        assert_eq!(submit().unwrap()["session"], receipt["session"]);
        let query = || {
            call_at(
                &socket,
                &Request::Status {
                    id: Some("restart-test".into()),
                },
            )
        };
        stack
            .wait(Duration::from_secs(60), || Ok(query()?["phase"] == "hover"))
            .unwrap();
        let mut child = stack.children.pop().unwrap();
        child.kill().unwrap();
        child.wait().unwrap();
        stack.launch(program(&binary, &[])).unwrap();
        stack
            .wait(Duration::from_secs(60), || {
                Ok(query().is_ok_and(|s| {
                    matches!(s["phase"].as_str(), Some("interrupted" | "needs_operator"))
                }))
            })
            .unwrap();
        let end = query().unwrap();
        assert_eq!(end["session"], receipt["session"]);
        assert_eq!(end["reason"], "daemon restarted during mission");
        assert_eq!(end["flight_number"], 1);
        assert_eq!(submit().unwrap(), end);
        assert_eq!(
            end["phase"], "interrupted",
            "recovery requires operator: {end}"
        );
        assert_eq!(stack.shutdown(), Vec::<String>::new());
        eprintln!("recovery recording: {}", path.display());
    }
}
