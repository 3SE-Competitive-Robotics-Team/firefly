use firefly_error::{Error, ErrorKind, IoResultExt, Result};
use std::fs;
use std::io::Read;
use std::os::unix::fs::PermissionsExt;
use std::os::unix::net::UnixDatagram;
use std::path::Path;
use std::process::{Command, Stdio};
use std::thread;
use std::time::{Duration, Instant};

use crate::watchdog::{
    BIND_TIMEOUT, HilTimer, RESTORE_SERVICE_TIMEOUT, Watchdog, bind, controller_name,
    restore_firefly,
};
use firefly_hil::gadget::{HEARTBEAT_SOCKET, HIL, write_descriptors};
use firefly_mission::hil_lifecycle::{BOARD_ROOT, BOARD_STATE, Session};

const GADGET: &str = "/sys/kernel/config/usb_gadget/g1";
const FFS_ROOT: &str = "/dev/usb-ffs";
const STATE_DIR: &str = "/opt/firefly/logs/hil";
const JOURNAL_TAG: &str = "firefly-hil-gadget";
const READY: &str = "/opt/firefly/logs/hil/descriptors_ready";
const UP_MARKER: &str = "/opt/firefly/logs/hil/up";
// /run scopes interrupted transitions to the current boot.
const PENDING: &str = "/run/firefly-hil-transition";
const CONTROLLERS: &str = "/sys/class/udc";
const WATCHDOG_SERVICE: &str = "firefly-usb-watchdog.service";
const SERVE_PID: &str = "/opt/firefly/logs/hil/serve.pid";
const ADBD: &str = "/usr/bin/adbd";
const START_STOP_DAEMON: &str = "/usr/sbin/start-stop-daemon";
const ADB: &str = "adb";
const ADBD_DESCRIPTOR_WAIT: Duration = Duration::from_secs(1);
/// 等待 `serve` 写描述符的上限。
const READY_TIMEOUT: Duration = Duration::from_secs(5);
const PROCESSES: &str = "/opt/firefly/configs/processes.toml";
const PROCESSES_DIR: &str = "/opt/firefly/configs";
const PROCESSES_HIL: &str = "processes-hil.toml";
/// 切换前的进程清单备份，恢复时原样写回。
const PROCESSES_BACKUP: &str = "/opt/firefly/configs/processes-normal.toml";
const FUNCTIONS: [&str; 2] = [ADB, HIL.name];

pub fn up() -> Result<()> {
    ensure_watchdog()?;
    let _transition = crate::transition::lock(Path::new(STATE_DIR))?;
    begin_transition()?;
    note("开始：停止 firefly 与 adbd，整块重建 gadget");
    if let Err(error) = up_inner() {
        note(&format!("up 失败：{error}"));
        eprintln!("hil-gadget up 失败：{error}；尝试恢复 adb");
        if let Err(restore) = restore_adb_inner() {
            eprintln!("恢复 adb 失败：{restore}；需要重启板子");
        }
        return Err(error);
    }
    Ok(())
}

fn up_inner() -> Result<()> {
    remove_file(READY)?;
    remove_file(UP_MARKER)?;
    stop_for_hil_transition()?;
    kill_serve();
    kill_adbd();
    set_device_role();
    switch_processes_to_hil()?;
    rebuild(true)?;
    Session::begin(Path::new(BOARD_ROOT), Path::new(BOARD_STATE))?;
    firefly_service("start", Some(RESTORE_SERVICE_TIMEOUT))?;
    fs::write(UP_MARKER, format!("{}\n", now_seconds()))
        .at_path("write HIL marker", Path::new(UP_MARKER))?;
    remove_file(PENDING)?;
    sync_disk();
    note("HIL gadget 已绑定：单个 hil 功能（OUT + IN）");
    println!("HIL gadget 已绑定：单个 hil 功能（OUT + IN）");
    Ok(())
}

pub fn serve() -> Result<()> {
    note("serve：打开 ep0 并写描述符");
    let mut ep0 = open_ep0(HIL.name)?;
    write_descriptors(&mut ep0, &HIL).map_err(|error| {
        Error::from(error)
            .with_operation("write descriptors")
            .with_context("function", HIL.name)
    })?;
    fs::write(READY, format!("{}\n", std::process::id()))
        .at_path("write HIL marker", Path::new(READY))?;
    note("serve：描述符已写入，保持 ep0");
    hold(&mut ep0).map_err(|e| Error::from(e).with_operation("read FunctionFS events"))
}

pub fn diag() -> Result<()> {
    ensure_watchdog()?;
    let _transition = crate::transition::lock(Path::new(STATE_DIR))?;
    begin_transition()?;
    note("diag：单个 hil 功能");
    stop_for_hil_transition()?;
    kill_serve();
    kill_adbd();
    let result = diag_inner(&[&HIL]);
    if let Err(error) = &result {
        note(&format!("diag 失败：{error}"));
    }
    note("diag：恢复 adb-only gadget");
    let restore = restore_adb_inner();
    result.and(restore)
}

fn diag_inner(functions: &[&firefly_hil::gadget::Function]) -> Result<()> {
    destroy_gadget()?;
    ensure_gadget()?;
    for function in functions {
        create_function(function.name)?;
        mount_function(function.name)?;
        link_function(function.name)?;
    }
    start_serve()?;
    wait_ready()?;
    for function in functions {
        let entries = describe_dir(&Path::new(FFS_ROOT).join(function.name));
        note(&format!("diag：{} 端点文件 {entries}", function.name));
    }
    note(&format!(
        "diag：UDC 绑定前 UDC={:?} 状态={:?}",
        read_trimmed(Path::new(GADGET).join("UDC").as_path()),
        read_trimmed(Path::new("/sys/class/udc/4100000.udc-controller/state"))
    ));
    match bind_udc() {
        Ok(()) => {
            for function in functions {
                let entries = describe_dir(&Path::new(FFS_ROOT).join(function.name));
                note(&format!(
                    "diag：绑定成功，{} 端点文件 {entries}",
                    function.name
                ));
            }
            Ok(())
        }
        Err(error) => {
            note(&format!("diag：绑定失败 {error}"));
            Err(error)
        }
    }
}

fn describe_dir(path: &Path) -> String {
    fs::read_dir(path).map_or_else(
        |error| format!("读目录失败 {error}"),
        |dir| {
            let mut names: Vec<String> = dir
                .filter_map(std::result::Result::ok)
                .map(|entry| entry.file_name().to_string_lossy().into_owned())
                .collect();
            names.sort();
            format!("{names:?}")
        },
    )
}

pub fn down() -> Result<()> {
    ensure_watchdog()?;
    let _transition = crate::transition::lock(Path::new(STATE_DIR))?;
    note("down：停止 firefly，恢复 adb-only gadget");
    restore_adb_inner()?;
    println!("HIL gadget 已移除，adb gadget 已恢复");
    Ok(())
}

fn ensure_watchdog() -> Result<()> {
    let status = Command::new("systemctl")
        .args(["start", WATCHDOG_SERVICE])
        .status()?;
    if !status.success() {
        return Err(Error::new(
            ErrorKind::Unavailable,
            format!("启动 {WATCHDOG_SERVICE} 失败：{status}"),
        ));
    }
    Ok(())
}

pub fn watchdog() -> Result<()> {
    let state = Path::new(STATE_DIR);
    let _instance = crate::transition::try_lock(state, "watchdog.lock")?
        .ok_or_else(|| Error::new(ErrorKind::Unavailable, "USB 看门狗已运行"))?;
    remove_file(HEARTBEAT_SOCKET)?;
    let heartbeat = UnixDatagram::bind(HEARTBEAT_SOCKET)?;
    fs::set_permissions(HEARTBEAT_SOCKET, fs::Permissions::from_mode(0o600))?;
    heartbeat.set_nonblocking(true)?;
    let watchdog = Watchdog {
        gadget: Path::new(GADGET),
        controllers: Path::new(CONTROLLERS),
        adb_endpoints: &Path::new(FFS_ROOT).join(ADB),
        state,
        pending: Path::new(PENDING),
        heartbeat,
    };
    let mut timer = HilTimer::default();
    loop {
        watchdog.poll(&mut timer, Instant::now(), || {
            note("watchdog：HIL 切换或主机心跳已停滞 60 秒，恢复 ADB");
            restore_adb_inner()
        })?;
        thread::sleep(Duration::from_secs(5));
    }
}

pub fn status() {
    println!(
        "UDC: {}",
        read_trimmed(Path::new(GADGET).join("UDC").as_path()).unwrap_or_default()
    );
    for name in FUNCTIONS {
        let mount = Path::new(FFS_ROOT).join(name);
        let entries: Vec<String> = fs::read_dir(&mount).map_or_default(|dir| {
            dir.filter_map(std::result::Result::ok)
                .map(|entry| entry.file_name().to_string_lossy().into_owned())
                .collect()
        });
        println!("{}: {entries:?}", mount.display());
    }
}

/// 重建 gadget：`hil = true` 只建 `hil` 功能，`false` 只建 adb。
fn rebuild(hil: bool) -> Result<()> {
    match rebuild_once(hil) {
        Ok(()) => Ok(()),
        Err(error) => {
            note(&format!("rebuild 首次失败：{error}；整块重建后重试"));
            thread::sleep(Duration::from_millis(500));
            rebuild_once(hil)
        }
    }
}

fn rebuild_once(hil: bool) -> Result<()> {
    destroy_gadget()?;
    ensure_gadget()?;
    if hil {
        create_function(HIL.name)?;
        mount_function(HIL.name)?;
        link_function(HIL.name)?;
        start_serve()?;
        wait_ready()?;
    } else {
        create_function(ADB)?;
        mount_function(ADB)?;
        link_function(ADB)?;
        kill_adbd();
        spawn_adbd()?;
        thread::sleep(ADBD_DESCRIPTOR_WAIT);
    }
    bind_udc()?;
    cycle_link();
    if hil {
        note(&format!(
            "绑定后 {} 端点文件 {:?}",
            HIL.name,
            describe_dir(&Path::new(FFS_ROOT).join(HIL.name))
        ));
    }
    note(&format!(
        "绑定后 UDC 状态 {:?}",
        read_trimmed(Path::new("/sys/class/udc/4100000.udc-controller/state"))
    ));
    Ok(())
}

/// 解绑并删除整个 `g1`，清掉残留的 `udc_name` 与接口计数。
fn destroy_gadget() -> Result<()> {
    let udc_path = Path::new(GADGET).join("UDC");
    if udc_path.exists() {
        match fs::write(&udc_path, "\n") {
            Ok(()) => {}
            Err(error) if error.raw_os_error() == Some(19) => {
                note("destroy：UDC 已处于解绑状态");
            }
            Err(error) => note(&format!("destroy：解绑 UDC 失败（继续删除）：{error}")),
        }
        wait_udc_empty(&udc_path, BIND_TIMEOUT);
    }
    for name in FUNCTIONS {
        let link = Path::new(GADGET)
            .join("configs/c.1")
            .join(format!("ffs.{name}"));
        remove_file(&link)?;
        umount(&Path::new(FFS_ROOT).join(name))?;
    }
    for name in FUNCTIONS {
        let function = Path::new(GADGET)
            .join("functions")
            .join(format!("ffs.{name}"));
        if function.exists() {
            remove_dir_with_retry(&function)?;
        }
    }
    for path in [
        "configs/c.1/strings/0x409",
        "configs/c.1",
        "strings/0x409",
        "",
    ] {
        let dir = Path::new(GADGET).join(path);
        if dir.exists() {
            remove_dir_with_retry(&dir)?;
        }
    }
    note("destroy：g1 已删除，计数器清零");
    Ok(())
}

fn ensure_gadget() -> Result<()> {
    for path in [
        "",
        "strings/0x409",
        "configs/c.1",
        "configs/c.1/strings/0x409",
        "functions",
    ] {
        let dir = Path::new(GADGET).join(path);
        fs::create_dir_all(&dir).at_path("create", &dir)?;
    }
    // configfs 新建 gadget 的 idVendor/idProduct 默认是 "0x0000"（不是空串），
    // 必须无条件写入，否则设备描述符会以 0000:0000 枚举。
    write_value(&Path::new(GADGET).join("idVendor"), "0x18d1")?;
    write_value(&Path::new(GADGET).join("idProduct"), "0x0002")?;
    write_value(
        &Path::new(GADGET).join("strings/0x409/manufacturer"),
        "Google.Inc",
    )?;
    write_value(
        &Path::new(GADGET).join("strings/0x409/product"),
        "Configfs ffs gadget",
    )?;
    write_value(
        &Path::new(GADGET).join("strings/0x409/serialnumber"),
        &adb_serial(),
    )?;
    write_value(&Path::new(GADGET).join("configs/c.1/bmAttributes"), "0xc0")?;
    write_value(&Path::new(GADGET).join("configs/c.1/MaxPower"), "500")
}

fn bind_udc() -> Result<()> {
    let name = controller_name(Path::new(CONTROLLERS))?;
    bind(&Path::new(GADGET).join("UDC"), &name)
        .map_err(|error| error.with_context("kernel", kernel_gadget_log()))
}

fn wait_udc_empty(path: &Path, timeout: Duration) -> bool {
    let deadline = Instant::now() + timeout;
    while Instant::now() < deadline {
        if read_trimmed(path).is_some_and(|value| value.is_empty()) {
            return true;
        }
        thread::sleep(Duration::from_millis(20));
    }
    false
}

fn adb_serial() -> String {
    fs::read_to_string("/etc/firefly/adb-serial")
        .ok()
        .and_then(|text| text.lines().next().map(|line| line.trim().to_owned()))
        .filter(|line| !line.is_empty())
        .unwrap_or_else(|| "firefly-0001".to_owned())
}

fn create_function(name: &str) -> Result<()> {
    let function = Path::new(GADGET)
        .join("functions")
        .join(format!("ffs.{name}"));
    fs::create_dir(&function).at_path("create", &function)
}

fn mount_function(name: &str) -> Result<()> {
    let mountpoint = Path::new(FFS_ROOT).join(name);
    fs::create_dir_all(&mountpoint).at_path("create", &mountpoint)?;
    if is_mounted(&mountpoint) {
        return Err(Error::new(
            ErrorKind::Unavailable,
            format!("{} 仍已挂载", mountpoint.display()),
        ));
    }
    let mut command = Command::new("mount");
    command.args(["-t", "functionfs"]);
    if name == ADB {
        command.args(["-o", "uid=2000,gid=2000"]);
    }
    command.arg(name).arg(&mountpoint);
    let output = command
        .output()
        .map_err(|error| Error::from(error).with_operation("spawn mount"))?;
    if !output.status.success() {
        let stderr = String::from_utf8_lossy(&output.stderr).trim().to_owned();
        note(&format!("mount {name} 失败：{stderr}"));
        return Err(Error::new(
            ErrorKind::Unavailable,
            format!("mount {name}：{stderr}"),
        ));
    }
    Ok(())
}

fn link_function(name: &str) -> Result<()> {
    let link = Path::new(GADGET)
        .join("configs/c.1")
        .join(format!("ffs.{name}"));
    let target = Path::new(GADGET)
        .join("functions")
        .join(format!("ffs.{name}"));
    std::os::unix::fs::symlink(&target, &link).at_path("link", &link)
}

fn begin_transition() -> Result<()> {
    fs::write(PENDING, "").at_path("mark USB transition", Path::new(PENDING))
}

/// Caller holds the transition lock through service startup and the final marker.
fn restore_adb_inner() -> Result<()> {
    begin_transition()?;
    note("restore：停止 HIL 进程，重建 adb-only gadget");
    restore_firefly(
        Path::new(BOARD_ROOT),
        Path::new(BOARD_STATE),
        |timeout| firefly_service("stop", Some(timeout)),
        || {
            kill_serve();
            kill_adbd();
            set_device_role();
            restore_processes()?;
            rebuild(false)?;
            firefly_service("start", Some(RESTORE_SERVICE_TIMEOUT))
        },
    )?;
    note("adb gadget 已恢复");
    remove_file(UP_MARKER)?;
    remove_file(PENDING)?;
    sync_disk();
    Ok(())
}

fn start_serve() -> Result<()> {
    let exe = std::env::current_exe()
        .map_err(|error| Error::from(error).with_operation("current_exe"))?;
    kill_serve();
    let status = Command::new(START_STOP_DAEMON)
        .args([
            "--start",
            "--background",
            "--make-pidfile",
            "--pidfile",
            SERVE_PID,
            "--startas",
            "/usr/bin/taskset",
            "--",
            "-c",
            "0",
            &exe.to_string_lossy(),
            "serve",
        ])
        .stdin(Stdio::null())
        .stdout(Stdio::null())
        .stderr(Stdio::null())
        .status()
        .map_err(|error| {
            Error::from(error)
                .with_operation("spawn")
                .with_context("command", "serve")
        })?;
    if !status.success() {
        return Err(Error::new(
            ErrorKind::Unavailable,
            format!(
                "start-stop-daemon 启动 serve 退出 {}",
                status.code().unwrap_or(-1)
            ),
        ));
    }
    Ok(())
}

fn wait_ready() -> Result<()> {
    let deadline = Instant::now() + READY_TIMEOUT;
    while Instant::now() < deadline {
        if Path::new(READY).is_file() {
            return Ok(());
        }
        thread::sleep(Duration::from_millis(20));
    }
    Err(Error::new(
        ErrorKind::Timeout,
        format!("描述符写入超时；日志：{}", read_log()),
    ))
}

fn spawn_adbd() -> Result<()> {
    // The HIL watchdog runs pinned to CPU 0, so adbd would inherit that mask; restore the
    // full online CPU set when the watchdog respawns adb.
    let online = fs::read_to_string("/sys/devices/system/cpu/online")
        .map_err(|error| Error::from(error).with_operation("read online CPUs"))?;
    Command::new("/usr/bin/taskset")
        .args(["-c", online.trim(), ADBD])
        .stdin(Stdio::null())
        .stdout(Stdio::null())
        .stderr(Stdio::null())
        .spawn()
        .map_err(|error| {
            Error::from(error)
                .with_operation("spawn")
                .with_context("command", ADBD)
        })?;
    Ok(())
}

fn hold(ep0: &mut fs::File) -> std::io::Result<()> {
    // `usb_functionfs_event` 是 12 字节（8 字节 setup + type + pad）；读长度
    // 必须是它的整数倍，否则内核直接返回 EINVAL 并关闭 ep0。
    let mut event = [0_u8; 12];
    loop {
        match ep0.read(&mut event) {
            Ok(0) => return Ok(()),
            Ok(_) => {}
            Err(error) if error.kind() == std::io::ErrorKind::Interrupted => {}
            Err(error) => return Err(error),
        }
    }
}

fn open_ep0(name: &str) -> Result<fs::File> {
    let path = Path::new(FFS_ROOT).join(name).join("ep0");
    fs::OpenOptions::new()
        .read(true)
        .write(true)
        .open(&path)
        .at_path("open", &path)
}

/// 切换到完整 HIL 进程清单；源文件必须由部署提供。
fn switch_processes_to_hil() -> Result<()> {
    let source = format!("{PROCESSES_DIR}/{PROCESSES_HIL}");
    if !Path::new(&source).is_file() {
        return Err(Error::new(
            ErrorKind::NotFound,
            format!("缺少 {source}（deploy 未带上）"),
        ));
    }
    switch_process_manifest(
        Path::new(&source),
        Path::new(PROCESSES),
        Path::new(PROCESSES_BACKUP),
    )?;
    note(&format!("进程清单已切到 {PROCESSES_HIL}"));
    sync_disk();
    Ok(())
}

fn restore_processes() -> Result<()> {
    if restore_process_manifest(Path::new(PROCESSES_BACKUP), Path::new(PROCESSES))? {
        note("进程清单已恢复为真机");
    }
    sync_disk();
    Ok(())
}

fn switch_process_manifest(source: &Path, active: &Path, backup: &Path) -> Result<()> {
    if !backup.exists() {
        fs::copy(active, backup).at_path("backup", active)?;
    }
    fs::copy(source, active).at_path("switch", active)?;
    Ok(())
}

fn restore_process_manifest(backup: &Path, active: &Path) -> Result<bool> {
    if !backup.exists() {
        return Ok(false);
    }
    fs::copy(backup, active).at_path("restore", active)?;
    remove_file(backup)?;
    Ok(true)
}

fn cycle_link() {
    let path = "/sys/class/udc/4100000.udc-controller/soft_connect";
    if !Path::new(path).exists() {
        return;
    }
    let _ = fs::write(path, "disconnect\n");
    thread::sleep(Duration::from_secs(2));
    let _ = fs::write(path, "connect\n");
    thread::sleep(Duration::from_millis(800));
    note(&format!(
        "cycle_link 完成，UDC 状态 {:?}",
        read_trimmed(Path::new("/sys/class/udc/4100000.udc-controller/state"))
    ));
}

fn set_device_role() {
    let path = "/sys/devices/platform/soc@3000000/10.usbc0/otg_role";
    let current = read_trimmed(Path::new(path)).unwrap_or_default();
    if Path::new(path).exists() && current != "usb_device" {
        // 写这个属性会 rmmod/insmod USB 控制器；已经处于设备模式时不动它。
        let _ = fs::write(path, "usb_device\n");
    }
    note(&format!(
        "otg_role={:?}",
        read_trimmed(Path::new(path)).unwrap_or_default()
    ));
}

fn stop_for_hil_transition() -> Result<()> {
    let state = Path::new(BOARD_STATE);
    let session = Session::current(Path::new(BOARD_ROOT), state);
    if let Some(session) = session {
        session.request_stop(state)?;
    }
    firefly_service("stop", session.map(|_| RESTORE_SERVICE_TIMEOUT))?;
    Session::clear(state)?;
    Ok(())
}

fn firefly_service(action: &str, timeout: Option<Duration>) -> Result<()> {
    let mut command = if let Some(timeout) = timeout {
        // Bound the systemctl client. systemd retains ownership of the stop job and service.
        let mut command = Command::new("/usr/bin/timeout");
        command.args([format!("{}s", timeout.as_secs()), "systemctl".to_owned()]);
        command
    } else {
        Command::new("systemctl")
    };
    command.args([action, "firefly.service"]);
    if action == "stop" {
        command.arg("firefly-daemon.service");
    }
    let status = command.status()?;
    if !status.success() {
        return Err(Error::new(
            if status.code() == Some(124) {
                ErrorKind::Timeout
            } else {
                ErrorKind::Unavailable
            },
            format!("systemctl {action} firefly.service: {status}"),
        ));
    }
    Ok(())
}

fn kill_adbd() {
    let _ = Command::new("pkill")
        .args(["-x", "adbd"])
        .stdout(Stdio::null())
        .stderr(Stdio::null())
        .status();
    // 内核在 adbd 关闭 ep0 后异步解绑 UDC；给驱动留出完成时间。
    thread::sleep(Duration::from_millis(700));
}

fn kill_serve() {
    let Some(pid) = read_trimmed(Path::new(SERVE_PID)).and_then(|text| text.parse::<i32>().ok())
    else {
        return;
    };
    if !fs::read(format!("/proc/{pid}/cmdline"))
        .is_ok_and(|args| args.ends_with(b"/hil-gadget\0serve\0"))
    {
        remove_file(SERVE_PID).ok();
        return;
    }
    let _ = Command::new("kill").arg(pid.to_string()).status();
    let deadline = Instant::now() + Duration::from_secs(2);
    while Instant::now() < deadline {
        if !Path::new(&format!("/proc/{pid}")).exists() {
            break;
        }
        thread::sleep(Duration::from_millis(20));
    }
    remove_file(SERVE_PID).ok();
}

fn umount(path: &Path) -> Result<()> {
    if !is_mounted(path) {
        return Ok(());
    }
    let _ = Command::new("umount")
        .arg(path)
        .stdout(Stdio::null())
        .stderr(Stdio::null())
        .status();
    if is_mounted(path) {
        note(&format!("umount {} 失败，改用惰性卸载", path.display()));
        let _ = Command::new("umount")
            .args(["-l"])
            .arg(path)
            .stdout(Stdio::null())
            .stderr(Stdio::null())
            .status();
        thread::sleep(Duration::from_millis(100));
    }
    if is_mounted(path) {
        return Err(Error::new(
            ErrorKind::Unavailable,
            format!("{} 无法卸载", path.display()),
        ));
    }
    Ok(())
}

fn is_mounted(path: &Path) -> bool {
    let target = path.to_string_lossy();
    fs::read_to_string("/proc/self/mounts").is_ok_and(|mounts| {
        mounts
            .lines()
            .any(|line| line.split_whitespace().nth(1) == Some(target.as_ref()))
    })
}

fn remove_dir_with_retry(path: &Path) -> Result<()> {
    for attempt in 1..=40 {
        match fs::remove_dir(path) {
            Ok(()) => return Ok(()),
            Err(error) => {
                if attempt == 40 {
                    return Err(Error::from(error)
                        .with_operation("remove gadget directory")
                        .with_context("path", path.display()));
                }
                thread::sleep(Duration::from_millis(50));
            }
        }
    }
    Ok(())
}

fn write_value(path: &Path, value: &str) -> Result<()> {
    fs::write(path, format!("{value}\n")).at_path("write", path)
}

fn read_trimmed(path: &Path) -> Option<String> {
    fs::read_to_string(path)
        .ok()
        .map(|text| text.trim().to_owned())
}

fn remove_file(path: impl AsRef<Path>) -> Result<()> {
    let path = path.as_ref();
    match fs::remove_file(path) {
        Ok(()) => Ok(()),
        Err(error) if error.kind() == std::io::ErrorKind::NotFound => Ok(()),
        Err(error) => Err(Error::from(error)
            .with_operation("remove")
            .with_context("path", path.display())),
    }
}

/// Record transition progress while the Firefly supervisor and its collector restart.
pub(crate) fn note(message: &str) {
    // The native journal length form preserves multiline command errors as a single entry.
    let mut entry = format!("SYSLOG_IDENTIFIER={JOURNAL_TAG}\nPRIORITY=6\nMESSAGE\n").into_bytes();
    entry.extend_from_slice(&(message.len() as u64).to_le_bytes());
    entry.extend_from_slice(message.as_bytes());
    entry.push(b'\n');
    if let Err(error) = UnixDatagram::unbound()
        .and_then(|socket| socket.send_to(&entry, "/run/systemd/journal/socket"))
    {
        eprintln!("{JOURNAL_TAG}: {message} (journal: {error})");
    } else if !Command::new("journalctl")
        .arg("--sync")
        .status()
        .is_ok_and(|status| status.success())
    {
        eprintln!("{JOURNAL_TAG}: could not sync journal");
    }
}

fn read_log() -> String {
    Command::new("journalctl")
        .args([
            "--boot",
            "--no-pager",
            "--output=cat",
            "--lines=6",
            "--identifier",
            JOURNAL_TAG,
        ])
        .output()
        .map_or_else(
            |error| error.to_string(),
            |output| {
                let bytes = if output.status.success() {
                    &output.stdout
                } else {
                    &output.stderr
                };
                String::from_utf8_lossy(&bytes[bytes.len().saturating_sub(4096)..]).into_owned()
            },
        )
}

fn kernel_gadget_log() -> String {
    Command::new("dmesg")
        .output()
        .ok()
        .map_or_else(String::new, |output| {
            String::from_utf8_lossy(&output.stdout)
                .lines()
                .filter(|line| line.contains("g1") || line.contains("udc"))
                .rev()
                .take(6)
                .collect::<Vec<_>>()
                .join(" | ")
        })
}

fn sync_disk() {
    let _ = Command::new("sync").status();
}

fn now_seconds() -> f64 {
    std::time::SystemTime::now()
        .duration_since(std::time::UNIX_EPOCH)
        .map_or(0.0, |elapsed| elapsed.as_secs_f64())
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn next_hil_session_restores_latest_normal_manifest() {
        let dir = Path::new(env!("CARGO_MANIFEST_DIR"))
            .join("../../../logs")
            .join(format!("test_hil_gadget_{}", std::process::id()));
        fs::create_dir_all(&dir).unwrap();
        let active = dir.join("processes.toml");
        let backup = dir.join("processes-normal.toml");
        let hil = dir.join("processes-hil.toml");
        fs::write(&active, "normal-v1").unwrap();
        fs::write(&hil, "hil").unwrap();
        switch_process_manifest(&hil, &active, &backup).unwrap();
        assert!(restore_process_manifest(&backup, &active).unwrap());
        assert_eq!(fs::read_to_string(&active).unwrap(), "normal-v1");
        assert!(!restore_process_manifest(&backup, &active).unwrap());

        fs::write(&active, "normal-v2").unwrap();
        switch_process_manifest(&hil, &active, &backup).unwrap();
        assert!(restore_process_manifest(&backup, &dir).is_err());
        assert!(backup.is_file());
        assert!(restore_process_manifest(&backup, &active).unwrap());
        let restored = fs::read_to_string(&active).unwrap();
        fs::remove_dir_all(&dir).unwrap();
        assert_eq!(restored, "normal-v2");
    }
}
