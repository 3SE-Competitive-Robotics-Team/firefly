use std::io::{self, Write};
use std::sync::Arc;
use std::sync::atomic::{AtomicU64, Ordering};
use std::sync::mpsc::{RecvTimeoutError, SyncSender, sync_channel};
use std::thread;
use std::time::Duration;

use logforth::Layout;
use logforth::layout::PlainTextLayout;

#[derive(Debug)]
struct QueuedStderr {
    lines: SyncSender<Vec<u8>>,
    lost: Arc<AtomicU64>,
}

impl logforth::Append for QueuedStderr {
    fn append(
        &self,
        record: &logforth::record::Record,
        diagnostics: &dyn logforth::Diagnostic,
    ) -> Result<(), logforth::Error> {
        let mut line = Vec::new();
        PlainTextLayout::default().format(record, diagnostics, &mut line)?;
        line.push(b'\n');
        if self.lines.try_send(line).is_err() {
            self.lost.fetch_add(1, Ordering::Relaxed);
        }
        Ok(())
    }

    fn flush(&self) -> Result<(), logforth::Error> {
        Ok(())
    }
}

/// Run a latency-sensitive HIL process with stderr writes and optional log IPC
/// publication on a dedicated worker. Capture timestamps and trace context at the caller.
/// # Errors
/// Returns worker startup, application, output, or recording integrity errors.
pub fn with_background_logging<T, E: From<io::Error>>(
    tag: Option<&'static str>,
    work: impl FnOnce() -> Result<T, E>,
) -> Result<T, E> {
    let (lines, queued) = sync_channel(super::QUEUE_CAP);
    let lost = Arc::new(AtomicU64::new(0));
    super::init_with_stderr(
        QueuedStderr {
            lines,
            lost: Arc::clone(&lost),
        },
        tag,
    );
    thread::scope(|scope| {
        let (stop, shutdown) = sync_channel::<()>(0);
        let (ready, started) = sync_channel(0);
        let worker = thread::Builder::new()
            .name("hil-logs".into())
            .spawn_scoped(scope, move || -> io::Result<()> {
                let node = tag
                    .map(|_| firefly_pubsub::node::create_node())
                    .transpose()
                    .map_err(io::Error::other)?;
                let ipc = tag
                    .zip(node.as_ref())
                    .map(|(tag, node)| super::init_ipc(node, tag));
                ready.send(()).map_err(io::Error::other)?;
                let mut reported = 0;
                loop {
                    let stopping = !matches!(
                        shutdown.recv_timeout(Duration::from_millis(5)),
                        Err(RecvTimeoutError::Timeout)
                    );
                    if let Some(ipc) = &ipc {
                        super::pump_log_ipc(ipc);
                    }
                    for line in queued.try_iter() {
                        io::stderr().write_all(&line)?;
                    }
                    let total = lost.load(Ordering::Relaxed);
                    if total != reported {
                        writeln!(
                            io::stderr(),
                            "HIL stderr queue overflow: {total} records lost"
                        )?;
                        reported = total;
                    }
                    if stopping {
                        return if total == 0 {
                            Ok(())
                        } else {
                            Err(io::Error::other(format!(
                                "HIL stderr recording incomplete: {total} records lost"
                            )))
                        };
                    }
                }
            })?;
        let result = started.recv().map(|()| work());
        drop(stop);
        let output = worker
            .join()
            .map_err(|_| io::Error::other("HIL log worker panicked"))?;
        output?;
        result.map_err(io::Error::other)?
    })
}

#[cfg(test)]
mod tests {
    use super::*;
    use logforth::Append;

    #[test]
    fn stalled_stderr_consumer_preserves_queued_output_and_counts_overflow() {
        let (lines, rx) = sync_channel(1);
        let appender = QueuedStderr {
            lines,
            lost: Arc::default(),
        };
        let record = logforth::record::RecordBuilder::default()
            .payload(format_args!("test heartbeat"))
            .build();
        appender.append(&record, &()).unwrap();
        appender.append(&record, &()).unwrap();
        assert_eq!(appender.lost.load(Ordering::Relaxed), 1);
        let mut expected = Vec::new();
        PlainTextLayout::default()
            .format(&record, &(), &mut expected)
            .unwrap();
        expected.push(b'\n');
        assert_eq!(rx.try_recv().unwrap(), expected);
        appender.append(&record, &()).unwrap();
        assert_eq!(rx.try_recv().unwrap(), expected);
    }
}
