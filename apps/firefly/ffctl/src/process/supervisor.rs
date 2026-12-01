//! 进程清单只在启动时读取；`enable`/`disable` 的改动由下一次 supervisor 启动生效。

use firefly_error::{Error, ErrorKind, IoResultExt, Result};
use std::fs;
use std::io::{BufRead, BufReader, Write};
use std::os::unix::fs::PermissionsExt;
use std::os::unix::net::{UnixListener, UnixStream};
use std::os::unix::process::CommandExt;
use std::path::Path;
use std::process::{Child, Command, Stdio};
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::{Arc, mpsc};
use std::thread;
use std::time::{Duration, Instant};

use firefly_archive::Run;
use firefly_archive::output::Output;
use nix::errno::Errno;
use nix::sys::signal::{Signal, kill};
use nix::unistd::Pid;
use signal_hook::consts::{SIGINT, SIGTERM};
use signal_hook::flag;

use crate::process::config::{Config, Process};
use crate::process::journal::Journal;
use crate::process::protocol::{ProcessState, ProcessStatus, Request, Response};

const START_DELAY: Duration = Duration::from_millis(300);
const STOP_TIMEOUT: Duration = Duration::from_secs(5);
const RESTART_BASE: Duration = Duration::from_secs(1);
const RESTART_MAX: Duration = Duration::from_secs(30);
const STABLE_RESET: Duration = Duration::from_secs(60);
const TICK: Duration = Duration::from_millis(100);
const REQUEST_TIMEOUT: Duration = Duration::from_secs(60);
const MAX_REQUEST: usize = 64 * 1024;

struct Managed {
    process: Process,
    output: Option<Output>,
    lifecycle: Lifecycle,
    restarts: u32,
}

/// Running owns a child with restart permission; Stopping retains it until reaped.
/// Backoff owns only a retry deadline. Stopped owns neither resource.
enum Lifecycle {
    Stopped,
    Running { child: Child, started_at: Instant },
    Backoff { restart_at: Instant },
    Stopping { child: Child, started_at: Instant },
}

impl Lifecycle {
    fn child(&self) -> Option<&Child> {
        match self {
            Self::Running { child, .. } | Self::Stopping { child, .. } => Some(child),
            Self::Stopped | Self::Backoff { .. } => None,
        }
    }

    fn child_mut(&mut self) -> Option<&mut Child> {
        match self {
            Self::Running { child, .. } | Self::Stopping { child, .. } => Some(child),
            Self::Stopped | Self::Backoff { .. } => None,
        }
    }

    fn state(&self) -> ProcessState {
        match self {
            Self::Stopped => ProcessState::Stopped,
            Self::Running { .. } => ProcessState::Running,
            Self::Backoff { .. } => ProcessState::Backoff,
            Self::Stopping { .. } => ProcessState::Stopping,
        }
    }

    /// Revoke restart permission before signaling; repeated stops retain the child.
    fn request_stop(&mut self) {
        *self = match std::mem::replace(self, Self::Stopped) {
            Self::Running { child, started_at } | Self::Stopping { child, started_at } => {
                Self::Stopping { child, started_at }
            }
            Self::Stopped | Self::Backoff { .. } => Self::Stopped,
        };
    }
}

pub(crate) fn run(path: &Path) -> Result<()> {
    let archive = if std::env::var_os("FIREFLY_RUN_DIR").is_some() {
        Run::recorder()
    } else {
        Run::board()
    }
    .map_err(|error| eprintln!("ffctl: boot archive: {error}"))
    .ok();
    let result = supervise(path, archive.as_ref());
    if let Err(reason) = &result
        && let Some(run) = archive
    {
        let logged = Output::new(run, "ffctl").and_then(|output| {
            output.line(std::process::id(), "stderr", reason.to_string().as_bytes());
            output.finish()
        });
        if let Err(error) = logged {
            eprintln!("ffctl: archive supervisor failure: {error}");
        }
    }
    result
}

fn supervise(path: &Path, archive: Option<&Run>) -> Result<()> {
    let config = Config::load(path)?;
    let shutdown = Arc::new(AtomicBool::new(false));
    for signal in [SIGTERM, SIGINT] {
        flag::register(signal, Arc::clone(&shutdown))
            .map_err(|error| Error::from(error).with_operation("安装信号处理"))?;
    }

    let listener = bind_socket()?;
    let journal = Journal::start(archive.cloned())
        .map_err(|error| eprintln!("ffctl: journal worker: {error}"))
        .ok();
    let (sender, receiver) = mpsc::channel::<(Request, mpsc::SyncSender<Response>)>();
    spawn_server(listener, sender, Arc::clone(&shutdown));

    let mut managed: Vec<Managed> = config
        .processes
        .into_iter()
        .map(|process| Managed {
            output: archive
                .map_or_else(
                    || Output::board(&process.name),
                    |run| Output::new(run.clone(), &process.name),
                )
                .map_err(|error| eprintln!("ffctl: text archive {}: {error}", process.name))
                .ok(),
            process,
            lifecycle: Lifecycle::Stopped,
            restarts: 0,
        })
        .collect();

    if let Some(failed) = bring_up(&mut managed) {
        eprintln!("ffctl: 自启动在 {failed} 处失败，保留已启动进程，supervisor 继续运行");
    }

    while !shutdown.load(Ordering::Relaxed) {
        while let Ok((request, reply)) = receiver.try_recv() {
            let _ = reply.send(handle(request, &mut managed));
        }
        monitor(&mut managed);
        thread::sleep(TICK);
    }

    let stopped = stop(&mut managed, &[]);
    let _ = fs::remove_file(firefly_mission::supervisor_socket_path());
    for entry in managed {
        if entry.lifecycle.child().is_none()
            && let Some(output) = entry.output
            && let Err(error) = output.finish()
        {
            eprintln!("ffctl: {} text archive: {error}", entry.process.name);
        }
    }
    if let Some(journal) = journal {
        journal.finish();
    }
    stopped.map(|_| ())
}

/// 按清单顺序拉起 `autostart = true` 的进程；遇到失败立即停止继续，返回失败的描述。
fn bring_up(managed: &mut [Managed]) -> Option<String> {
    for entry in managed {
        if !entry.process.autostart {
            continue;
        }
        let name = entry.process.name.clone();
        match spawn(entry) {
            Ok(child) => {
                entry.lifecycle = Lifecycle::Running {
                    child,
                    started_at: Instant::now(),
                };
                entry.restarts = 0;
                thread::sleep(START_DELAY);
                let exited = entry
                    .lifecycle
                    .child_mut()
                    .and_then(|child| child.try_wait().ok())
                    .flatten();
                if let Some(status) = exited {
                    entry.lifecycle = Lifecycle::Stopped;
                    eprintln!("ffctl: {name} 启动后立即退出（{status}）");
                    return Some(format!("{name}（{status}）"));
                }
            }
            Err(error) => {
                entry.lifecycle = Lifecycle::Stopped;
                eprintln!("ffctl: {name} 启动失败：{error}");
                return Some(format!("{name}（{error}）"));
            }
        }
    }
    None
}

fn monitor(managed: &mut [Managed]) {
    let now = Instant::now();
    for entry in &mut *managed {
        let exited = match entry.lifecycle.child_mut() {
            Some(child) => match child.try_wait() {
                Ok(status) => status,
                Err(error) => {
                    eprintln!("ffctl: {} try_wait: {error}", entry.process.name);
                    None
                }
            },
            None => None,
        };

        if let Some(status) = exited {
            if matches!(entry.lifecycle, Lifecycle::Running { .. }) {
                entry.restarts = entry.restarts.saturating_add(1);
                let delay = backoff(entry.restarts);
                eprintln!(
                    "ffctl: {} 退出（{status}），{}s 后重启",
                    entry.process.name,
                    delay.as_secs()
                );
                entry.lifecycle = Lifecycle::Backoff {
                    restart_at: now + delay,
                };
            } else {
                entry.lifecycle = Lifecycle::Stopped;
                eprintln!("ffctl: {} 已停止（{status}）", entry.process.name);
            }
        } else if entry.restarts > 0
            && matches!(entry.lifecycle,
                Lifecycle::Running { started_at, .. } | Lifecycle::Stopping { started_at, .. }
                    if now.saturating_duration_since(started_at) >= STABLE_RESET)
        {
            entry.restarts = 0;
        }

        if matches!(entry.lifecycle, Lifecycle::Backoff { restart_at } if now >= restart_at) {
            match spawn(entry) {
                Ok(child) => {
                    entry.lifecycle = Lifecycle::Running {
                        child,
                        started_at: now,
                    };
                }
                Err(error) => {
                    entry.restarts = entry.restarts.saturating_add(1);
                    let delay = backoff(entry.restarts);
                    eprintln!(
                        "ffctl: {} 重启失败（{error}），{}s 后重试",
                        entry.process.name,
                        delay.as_secs()
                    );
                    entry.lifecycle = Lifecycle::Backoff {
                        restart_at: now + delay,
                    };
                }
            }
        }
    }
}

fn handle(request: Request, managed: &mut [Managed]) -> Response {
    let result = match request {
        Request::Start { names } => start(managed, &names),
        Request::Stop { names } => stop(managed, &names),
        Request::Restart { names } => restart(managed, &names),
        Request::Status => Ok(String::new()),
    };
    match result {
        Ok(message) => Response {
            ok: true,
            message,
            processes: statuses(managed),
        },
        Err(error) => Response {
            ok: false,
            message: error.to_string(),
            processes: statuses(managed),
        },
    }
}

fn start(managed: &mut [Managed], names: &[String]) -> Result<String> {
    let mut indices = resolve_indices(managed, names, Defaults::Autostart)?;
    indices.sort_unstable();
    let mut started = Vec::new();
    for index in indices {
        if managed[index].lifecycle.child().is_some() {
            continue;
        }
        let child = spawn(&managed[index])?;
        managed[index].lifecycle = Lifecycle::Running {
            child,
            started_at: Instant::now(),
        };
        managed[index].restarts = 0;
        started.push(managed[index].process.name.clone());
    }
    if started.is_empty() {
        Ok("没有需要启动的进程".to_owned())
    } else {
        Ok(format!("已启动：{}", started.join(", ")))
    }
}

fn stop(managed: &mut [Managed], names: &[String]) -> Result<String> {
    let mut indices = resolve_indices(managed, names, Defaults::All)?;
    indices.sort_unstable();
    let mut stopped = Vec::new();
    let mut errors = Vec::new();
    for index in indices.into_iter().rev() {
        let entry = &mut managed[index];
        let scheduled = matches!(entry.lifecycle, Lifecycle::Backoff { .. });
        entry.lifecycle.request_stop();
        if entry.lifecycle.child().is_none() {
            if scheduled {
                stopped.push(entry.process.name.clone());
            }
            continue;
        }
        match stop_child(entry, STOP_TIMEOUT) {
            Ok(()) => stopped.push(entry.process.name.clone()),
            Err(error) => errors.push(error.to_string()),
        }
    }
    if errors.is_empty() {
        if stopped.is_empty() {
            Ok("没有运行中的进程".to_owned())
        } else {
            Ok(format!("已停止：{}", stopped.join(", ")))
        }
    } else {
        Err(Error::new(ErrorKind::Unavailable, errors.join("；")))
    }
}

fn restart(managed: &mut [Managed], names: &[String]) -> Result<String> {
    let stop_result = stop(managed, names);
    let start_result = start(managed, names);
    match (stop_result, start_result) {
        (Ok(stop), Ok(start)) => Ok(format!("{stop}；{start}")),
        (stop, start) => Err(Error::new(
            ErrorKind::Unavailable,
            format!(
                "{}；{}",
                stop.unwrap_or_else(|error| error.to_string()),
                start.unwrap_or_else(|error| error.to_string())
            ),
        )),
    }
}

fn stop_child(entry: &mut Managed, timeout: Duration) -> Result<()> {
    let name = entry.process.name.clone();
    let Some(pid) = entry.lifecycle.child().map(Child::id) else {
        return Ok(());
    };
    let pid = i32::try_from(pid).map_err(|e| {
        Error::caused_by(ErrorKind::OutOfRange, "process id out of range", e)
            .with_context("process", &name)
    })?;
    match kill(Pid::from_raw(pid), Signal::SIGINT) {
        Ok(()) | Err(Errno::ESRCH) => {}
        Err(error) => {
            return Err(Error::from(std::io::Error::from(error))
                .with_operation("signal process")
                .with_context("process", &name));
        }
    }

    let deadline = Instant::now() + timeout;
    loop {
        let exited = {
            let child = entry
                .lifecycle
                .child_mut()
                .ok_or_else(|| Error::new(ErrorKind::Internal, format!("{name} 状态不一致")))?;
            match child.try_wait() {
                Ok(status) => status,
                Err(error) => {
                    return Err(Error::from(error)
                        .with_operation("wait for process")
                        .with_context("process", &name));
                }
            }
        };
        if let Some(status) = exited {
            entry.lifecycle = Lifecycle::Stopped;
            eprintln!("ffctl: {name} 已停止（{status}）");
            return Ok(());
        }
        if Instant::now() >= deadline {
            return Err(Error::new(
                ErrorKind::Timeout,
                format!("{name} 在 {}s 内未退出", timeout.as_secs()),
            ));
        }
        thread::sleep(Duration::from_millis(50));
    }
}

#[derive(Clone, Copy)]
enum Defaults {
    All,
    Autostart,
}

fn resolve_indices(
    managed: &[Managed],
    names: &[String],
    defaults: Defaults,
) -> Result<Vec<usize>> {
    if names.is_empty() {
        return Ok(managed
            .iter()
            .enumerate()
            .filter(|(_, entry)| match defaults {
                Defaults::All => true,
                Defaults::Autostart => entry.process.autostart,
            })
            .map(|(index, _)| index)
            .collect());
    }
    let mut indices = Vec::new();
    for name in names {
        let index = managed
            .iter()
            .position(|entry| &entry.process.name == name)
            .ok_or_else(|| Error::new(ErrorKind::NotFound, format!("未知进程：{name}")))?;
        if !indices.contains(&index) {
            indices.push(index);
        }
    }
    Ok(indices)
}

fn statuses(managed: &[Managed]) -> Vec<ProcessStatus> {
    managed
        .iter()
        .map(|entry| ProcessStatus {
            name: entry.process.name.clone(),
            running: entry.lifecycle.child().is_some(),
            pid: entry.lifecycle.child().map(Child::id),
            restarts: entry.restarts,
            state: Some(entry.lifecycle.state()),
        })
        .collect()
}

fn spawn(entry: &Managed) -> Result<Child> {
    let process = &entry.process;
    let program = process
        .command
        .first()
        .ok_or_else(|| Error::new(ErrorKind::InvalidArgument, "command 为空"))?;
    let mut command = Command::new(program);
    if entry.output.is_some() {
        command.stdout(Stdio::piped()).stderr(Stdio::piped());
    }
    let mut child = command
        .args(&process.command[1..])
        .stdin(Stdio::null())
        .process_group(0)
        .spawn()
        .map_err(|error| {
            Error::from(error)
                .with_operation("spawn")
                .with_context("process", &process.name)
        })?;
    if let Some(output) = &entry.output {
        output.line(child.id(), "supervisor", b"started");
        output.attach(&mut child);
    }
    Ok(child)
}

fn backoff(attempt: u32) -> Duration {
    let shift = attempt.saturating_sub(1).min(5);
    (RESTART_BASE * (1_u32 << shift)).min(RESTART_MAX)
}

fn bind_socket() -> Result<UnixListener> {
    let path = firefly_mission::supervisor_socket_path();
    let directory = path
        .parent()
        .ok_or_else(|| Error::new(ErrorKind::InvalidArgument, "supervisor socket 没有父目录"))?;
    fs::create_dir_all(directory).at_path("创建", directory)?;
    fs::set_permissions(directory, fs::Permissions::from_mode(0o755))
        .at_path("chmod", directory)?;

    if path.exists() {
        if UnixStream::connect(&path).is_ok() {
            return Err(Error::new(ErrorKind::Unavailable, "supervisor 已在运行"));
        }
        fs::remove_file(&path)
            .map_err(|error| Error::from(error).with_operation("删除旧 socket"))?;
    }
    let listener = UnixListener::bind(&path).map_err(|error| {
        Error::from(error)
            .with_operation("bind supervisor socket")
            .with_context("path", path.display())
    })?;
    fs::set_permissions(&path, fs::Permissions::from_mode(0o600)).map_err(|error| {
        Error::from(error)
            .with_operation("chmod")
            .with_context("path", path.display())
    })?;
    Ok(listener)
}

fn spawn_server(
    listener: UnixListener,
    sender: mpsc::Sender<(Request, mpsc::SyncSender<Response>)>,
    shutdown: Arc<AtomicBool>,
) {
    if let Err(error) = listener.set_nonblocking(true) {
        eprintln!("ffctl: supervisor socket 设为非阻塞失败: {error}");
        return;
    }
    let _ = thread::spawn(move || {
        while !shutdown.load(Ordering::Relaxed) {
            match listener.accept() {
                Ok((stream, _)) => {
                    let sender = sender.clone();
                    let _ = thread::spawn(move || serve(stream, &sender));
                }
                Err(error) if error.kind() == std::io::ErrorKind::WouldBlock => {
                    thread::sleep(TICK);
                }
                Err(error) => {
                    eprintln!("ffctl: supervisor accept: {error}");
                    break;
                }
            }
        }
    });
}

fn serve(mut stream: UnixStream, sender: &mpsc::Sender<(Request, mpsc::SyncSender<Response>)>) {
    let response = match read_request(&stream) {
        Ok(request) => {
            let (reply_sender, reply_receiver) = mpsc::sync_channel(1);
            if sender.send((request, reply_sender)).is_err() {
                error_response("supervisor 已停止")
            } else {
                reply_receiver
                    .recv_timeout(REQUEST_TIMEOUT)
                    .unwrap_or_else(|_| error_response("supervisor 响应超时"))
            }
        }
        Err(error) => error_response(&error.to_string()),
    };
    if let Ok(text) = serde_json::to_string(&response) {
        let _ = stream.write_all(text.as_bytes());
        let _ = stream.write_all(b"\n");
        let _ = stream.flush();
    }
}

fn read_request(stream: &UnixStream) -> Result<Request> {
    let clone = stream
        .try_clone()
        .map_err(|error| Error::from(error).with_operation("复制 socket"))?;
    let mut reader = BufReader::new(clone);
    let mut line = String::new();
    let read = reader
        .read_line(&mut line)
        .map_err(|error| Error::from(error).with_operation("读取请求"))?;
    if read == 0 {
        return Err(Error::new(ErrorKind::InvalidArgument, "空请求"));
    }
    if line.len() > MAX_REQUEST {
        return Err(Error::new(ErrorKind::InvalidArgument, "请求过大"));
    }
    serde_json::from_str(&line)
        .map_err(|error| Error::caused_by(ErrorKind::InvalidData, "解析请求", error))
}

fn error_response(message: &str) -> Response {
    Response {
        ok: false,
        message: message.to_owned(),
        processes: Vec::new(),
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// stdin keeps the child alive; closing it lets every test reap its own process.
    struct Fixture(Managed);

    impl Fixture {
        fn running() -> Self {
            let mut child = Command::new("/bin/sh")
                .args(["-c", "trap '' INT; printf 'ready\\n'; read -r line"])
                .stdin(Stdio::piped())
                .stdout(Stdio::piped())
                .stderr(Stdio::null())
                .spawn()
                .unwrap();
            let mut ready = String::new();
            BufReader::new(child.stdout.take().unwrap())
                .read_line(&mut ready)
                .unwrap();
            assert_eq!(ready, "ready\n");
            let mut entry = pending_restart("fixture");
            entry.lifecycle = Lifecycle::Running {
                child,
                started_at: Instant::now(),
            };
            Self(entry)
        }

        fn exit(&mut self) {
            if let Some(child) = self.0.lifecycle.child_mut() {
                drop(child.stdin.take());
                child.wait().unwrap();
            }
        }
    }

    impl Drop for Fixture {
        fn drop(&mut self) {
            self.exit();
        }
    }

    fn pending_restart(name: &str) -> Managed {
        Managed {
            output: None,
            process: Process {
                name: name.to_owned(),
                command: vec!["pending-restart-fixture".to_owned()],
                autostart: true,
            },
            lifecycle: Lifecycle::Backoff {
                restart_at: Instant::now(),
            },
            restarts: 1,
        }
    }

    #[test]
    fn stop_cancels_a_selected_pending_restart() {
        let mut managed = [pending_restart("selected"), pending_restart("other")];

        let message = stop(&mut managed, &["selected".to_owned()]).unwrap();

        assert!(matches!(managed[0].lifecycle, Lifecycle::Stopped));
        assert!(message.contains("selected"));
        assert!(matches!(managed[1].lifecycle, Lifecycle::Backoff { .. }));
    }

    #[test]
    fn stop_without_names_cancels_pending_restarts() {
        let mut managed = [pending_restart("first"), pending_restart("second")];

        stop(&mut managed, &[]).unwrap();
        monitor(&mut managed);

        assert!(
            managed
                .iter()
                .all(|entry| matches!(entry.lifecycle, Lifecycle::Stopped))
        );
        assert!(managed.iter().all(|entry| entry.restarts == 1));
    }

    #[test]
    fn repeated_stop_is_idle_and_unknown_names_leave_backoff_intact() {
        let mut managed = [pending_restart("selected")];
        assert!(stop(&mut managed, &["unknown".to_owned()]).is_err());
        assert!(matches!(managed[0].lifecycle, Lifecycle::Backoff { .. }));
        stop(&mut managed, &[]).unwrap();
        assert_eq!(stop(&mut managed, &[]).unwrap(), "没有运行中的进程");
        monitor(&mut managed);
        assert_eq!(statuses(&managed)[0].state, Some(ProcessState::Stopped));
    }

    #[test]
    fn unexpected_exit_schedules_one_retry_and_stop_cancels_it() {
        let mut fixture = Fixture::running();
        fixture.exit();
        monitor(std::slice::from_mut(&mut fixture.0));
        assert_eq!(fixture.0.restarts, 2);
        assert!(
            matches!(fixture.0.lifecycle, Lifecycle::Backoff { restart_at }
            if restart_at > Instant::now())
        );
        let status = statuses(std::slice::from_ref(&fixture.0)).remove(0);
        assert_eq!(status.state, Some(ProcessState::Backoff));
        assert!(!status.running);
        assert!(status.pid.is_none());
        stop(std::slice::from_mut(&mut fixture.0), &[]).unwrap();
        monitor(std::slice::from_mut(&mut fixture.0));
        assert!(matches!(fixture.0.lifecycle, Lifecycle::Stopped));
        assert_eq!(fixture.0.restarts, 2);
    }

    #[test]
    fn stop_timeout_retains_child_and_prevents_restart_after_exit() {
        let mut fixture = Fixture::running();
        let pid = fixture.0.lifecycle.child().unwrap().id();
        fixture.0.lifecycle.request_stop();
        assert!(stop_child(&mut fixture.0, Duration::ZERO).is_err());
        fixture.0.lifecycle.request_stop();
        assert!(stop_child(&mut fixture.0, Duration::ZERO).is_err());
        assert_eq!(
            start(std::slice::from_mut(&mut fixture.0), &[]).unwrap(),
            "没有需要启动的进程"
        );
        let status = statuses(std::slice::from_ref(&fixture.0)).remove(0);
        assert_eq!(status.state, Some(ProcessState::Stopping));
        assert_eq!(status.pid, Some(pid));
        assert!(status.running);
        fixture.exit();
        monitor(std::slice::from_mut(&mut fixture.0));
        assert!(matches!(fixture.0.lifecycle, Lifecycle::Stopped));
        assert_eq!(fixture.0.restarts, 1);
    }

    #[test]
    fn stable_running_child_resets_restart_count() {
        let mut fixture = Fixture::running();
        if let Lifecycle::Running { started_at, .. } = &mut fixture.0.lifecycle {
            *started_at = Instant::now().checked_sub(STABLE_RESET).unwrap();
        }
        monitor(std::slice::from_mut(&mut fixture.0));
        assert_eq!(fixture.0.restarts, 0);
        assert!(matches!(fixture.0.lifecycle, Lifecycle::Running { .. }));
    }

    #[test]
    fn failed_manual_start_preserves_retry_and_failed_retry_advances_backoff() {
        let mut managed = [pending_restart("empty-command")];
        managed[0].process.command.clear();
        assert!(start(&mut managed, &[]).is_err());
        assert!(matches!(managed[0].lifecycle, Lifecycle::Backoff { .. }));
        assert_eq!(managed[0].restarts, 1);
        monitor(&mut managed);
        assert_eq!(managed[0].restarts, 2);
        assert!(
            matches!(managed[0].lifecycle, Lifecycle::Backoff { restart_at }
            if restart_at > Instant::now())
        );
        monitor(&mut managed);
        assert_eq!(managed[0].restarts, 2);
    }

    #[test]
    fn start_and_retry_reap_children_and_preserve_restart_policy() {
        let name = format!("ffctl-lifecycle-test-{}", std::process::id());
        let root = firefly_config::paths::root()
            .join("target/ffctl-tests")
            .join(&name);
        let run = Run::create_at(&root, "test").unwrap();
        let mut fixture = Fixture(pending_restart(&name));
        fixture.0.output = Some(Output::new(run.clone(), &name).unwrap());
        fixture.0.lifecycle = Lifecycle::Stopped;
        fixture.0.process.command = vec![
            "/bin/sh".into(),
            "-c".into(),
            "echo hello; echo warning >&2".into(),
        ];

        start(std::slice::from_mut(&mut fixture.0), &[]).unwrap();
        assert_eq!(fixture.0.restarts, 0);
        let pid = fixture.0.lifecycle.child().unwrap().id();
        start(std::slice::from_mut(&mut fixture.0), &[]).unwrap();
        assert_eq!(fixture.0.lifecycle.child().unwrap().id(), pid);
        fixture.exit();
        monitor(std::slice::from_mut(&mut fixture.0));
        assert_eq!(fixture.0.restarts, 1);
        assert!(matches!(fixture.0.lifecycle, Lifecycle::Backoff { .. }));

        fixture.0.lifecycle = Lifecycle::Backoff {
            restart_at: Instant::now(),
        };
        monitor(std::slice::from_mut(&mut fixture.0));
        assert!(matches!(fixture.0.lifecycle, Lifecycle::Running { .. }));
        assert_eq!(fixture.0.restarts, 1);
        fixture.exit();
        monitor(std::slice::from_mut(&mut fixture.0));
        assert_eq!(fixture.0.restarts, 2);
        start(std::slice::from_mut(&mut fixture.0), &[]).unwrap();
        assert_eq!(fixture.0.restarts, 0);
        fixture.exit();
        stop(std::slice::from_mut(&mut fixture.0), &[]).unwrap();
        assert!(matches!(fixture.0.lifecycle, Lifecycle::Stopped));

        assert!(bring_up(std::slice::from_mut(&mut fixture.0)).is_some());
        assert!(matches!(fixture.0.lifecycle, Lifecycle::Stopped));
        fixture.0.output.take().unwrap().finish().unwrap();
        let logs: String = fs::read_dir(run.path().join("text"))
            .unwrap()
            .map(|e| fs::read_to_string(e.unwrap().path()).unwrap())
            .collect();
        assert!(logs.contains(&format!("{pid} stdout hello\n")));
        assert!(logs.contains(&format!("{pid} stderr warning\n")));
        assert_eq!(logs.matches(" supervisor started\n").count(), 4);
        drop(run);
        fs::remove_dir_all(root).unwrap();
    }

    #[test]
    fn unix_socket_status_preserves_lifecycle_and_legacy_fields() {
        let (mut client, server) = UnixStream::pair().unwrap();
        client
            .set_read_timeout(Some(Duration::from_secs(5)))
            .unwrap();
        let (sender, receiver) = mpsc::channel();
        let serving = thread::spawn(move || serve(server, &sender));
        client.write_all(b"{\"cmd\":\"status\"}\n").unwrap();
        let (request, reply) = receiver.recv_timeout(Duration::from_secs(5)).unwrap();
        reply
            .send(handle(request, &mut [pending_restart("fixture")]))
            .unwrap();
        let mut text = String::new();
        BufReader::new(client).read_line(&mut text).unwrap();
        serving.join().unwrap();
        let response: Response = serde_json::from_str(&text).unwrap();
        assert!(response.ok);
        assert_eq!(response.processes[0].state, Some(ProcessState::Backoff));
        assert!(!response.processes[0].running);
        assert!(response.processes[0].pid.is_none());
    }

    #[test]
    fn backoff_is_bounded() {
        assert_eq!(backoff(1), Duration::from_secs(1));
        assert_eq!(backoff(2), Duration::from_secs(2));
        assert_eq!(backoff(3), Duration::from_secs(4));
        assert_eq!(backoff(6), RESTART_MAX);
        assert_eq!(backoff(100), RESTART_MAX);
    }
}
