//! 感知进程启停：复用 `ffctl` supervisor 的控制 socket，不另建进程监管。
//!
//! 请求在独立线程串行发送，起飞悬停期间的重启不会阻塞任务状态机。

use serde_json::{Value, json};
use std::{
    io::{BufRead, BufReader, Write},
    os::unix::net::UnixStream,
    sync::mpsc,
    thread,
    time::Duration,
};

const RESPONSE_TIMEOUT: Duration = Duration::from_secs(30);

#[derive(Clone, Copy)]
pub enum Action {
    Restart,
    Stop,
}

impl Action {
    const fn command(self) -> &'static str {
        match self {
            Self::Restart => "restart",
            Self::Stop => "stop",
        }
    }
}

pub struct Supervisor {
    sender: mpsc::Sender<(Action, Vec<String>)>,
}

impl Supervisor {
    #[cfg(test)]
    pub fn test_channel() -> (Self, mpsc::Receiver<(Action, Vec<String>)>) {
        let (sender, receiver) = mpsc::channel();
        (Self { sender }, receiver)
    }

    pub fn spawn() -> Self {
        let (sender, receiver) = mpsc::channel::<(Action, Vec<String>)>();
        let _ = thread::Builder::new()
            .name("sensor-supervisor".into())
            .spawn(move || {
                while let Ok((action, names)) = receiver.recv() {
                    if let Err(error) = request(action, &names) {
                        eprintln!(
                            "firefly-daemon: supervisor {} {} 失败: {error}",
                            action.command(),
                            names.join(",")
                        );
                    }
                }
            });
        Self { sender }
    }

    pub fn request(&self, action: Action, names: &[&str]) {
        let _ = self.sender.send((
            action,
            names.iter().map(|name| (*name).to_owned()).collect(),
        ));
    }
}

fn request(action: Action, names: &[String]) -> std::io::Result<()> {
    let mut stream = UnixStream::connect(firefly_mission::supervisor_socket_path())?;
    stream.set_read_timeout(Some(RESPONSE_TIMEOUT))?;
    stream.set_write_timeout(Some(RESPONSE_TIMEOUT))?;
    let payload = json!({"cmd": action.command(), "names": names});
    let mut line = serde_json::to_string(&payload)?;
    line.push('\n');
    stream.write_all(line.as_bytes())?;
    stream.flush()?;
    let mut response = String::new();
    BufReader::new(stream).read_line(&mut response)?;
    let response: Value = serde_json::from_str(&response)?;
    if response.get("ok") == Some(&Value::Bool(true)) {
        eprintln!(
            "firefly-daemon: supervisor {} {}: {}",
            action.command(),
            names.join(","),
            response
                .get("message")
                .and_then(Value::as_str)
                .unwrap_or_default()
        );
        Ok(())
    } else {
        Err(std::io::Error::other(
            response
                .get("message")
                .and_then(Value::as_str)
                .unwrap_or("supervisor rejected the request")
                .to_owned(),
        ))
    }
}
