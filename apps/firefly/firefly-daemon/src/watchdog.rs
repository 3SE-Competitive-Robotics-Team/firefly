use std::io;
use std::os::{
    linux::net::SocketAddrExt,
    unix::{
        ffi::OsStrExt,
        net::{SocketAddr, UnixDatagram},
    },
};
use std::time::{Duration, Instant};

pub struct Watchdog {
    socket: UnixDatagram,
    interval: Option<Duration>,
    last: Instant,
    last_stop_notice: Option<Instant>,
}

impl Watchdog {
    pub fn ready() -> io::Result<Option<Self>> {
        let timeout = sd_notify::watchdog_enabled();
        let Some(path) = std::env::var_os("NOTIFY_SOCKET") else {
            if timeout.is_some() {
                return Err(io::Error::other("systemd watchdog requires NOTIFY_SOCKET"));
            }
            return Ok(None);
        };
        let address = if let Some(name) = path.as_bytes().strip_prefix(b"@") {
            SocketAddr::from_abstract_name(name)?
        } else {
            SocketAddr::from_pathname(path)?
        };
        let socket = UnixDatagram::unbound()?;
        socket.set_nonblocking(true)?;
        socket.connect_addr(&address)?;
        socket.send(b"READY=1")?;
        Ok(Some(Self {
            socket,
            interval: timeout.map(|timeout| timeout / 2),
            last: Instant::now(),
            last_stop_notice: None,
        }))
    }

    pub fn completed_iteration(&mut self) -> io::Result<()> {
        if self
            .interval
            .is_some_and(|interval| self.last.elapsed() >= interval)
        {
            self.socket.send(b"WATCHDOG=1")?;
            self.last = Instant::now();
        }
        Ok(())
    }

    pub fn waiting_for_pad_ground(&mut self) -> io::Result<()> {
        if self
            .last_stop_notice
            .is_some_and(|last| last.elapsed() < Duration::from_secs(2))
        {
            return Ok(());
        }
        self.last_stop_notice = Some(Instant::now());
        self.socket.send(
            b"STOPPING=1\nSTATUS=Waiting for confirmed DISARMED before releasing Pad control\nEXTEND_TIMEOUT_USEC=10000000\nWATCHDOG=1",
        )?;
        Ok(())
    }
}
