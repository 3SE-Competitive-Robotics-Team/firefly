use firefly_error::{Error, ErrorKind, Result};
use firefly_pubsub::{
    camera::{CAMERA_LEFT_TOPIC, CAMERA_RIGHT_TOPIC},
    event::{TopicListener, wait_and_process},
    node::create_node,
};
use iceoryx2::prelude::{CallbackProgression, WaitSetBuilder, ipc};
use iceoryx2_bb_posix::socket_pair::StreamingSocket;
use std::sync::mpsc::{Receiver, sync_channel};

pub(super) struct Worker {
    completed: StreamingSocket,
    requests: Receiver<()>,
}

impl Worker {
    pub(super) fn ready(&self) -> Result<bool> {
        let sent = self
            .completed
            .blocking_send(&[1])
            .map_err(|e| Error::caused_by(ErrorKind::Io, "signal depth worker availability", e))?;
        if sent != 1 {
            return Err(Error::new(ErrorKind::Io, "short depth worker notification"));
        }
        Ok(self.requests.recv().is_ok())
    }
}

pub(super) fn run(infer: impl FnOnce(&Worker) -> Result<()> + Send + 'static) -> Result<()> {
    let node = create_node()?;
    let left = TopicListener::with_topic(&node, CAMERA_LEFT_TOPIC)?;
    let right = TopicListener::with_topic(&node, CAMERA_RIGHT_TOPIC)?;
    let (socket, completed) = StreamingSocket::create_pair()
        .map_err(|e| Error::caused_by(ErrorKind::Unavailable, "open depth completion socket", e))?;
    let waitset = WaitSetBuilder::new()
        .create::<ipc::Service>()
        .map_err(|e| Error::caused_by(ErrorKind::Unavailable, "create depth waitset", e))?;
    let attach = |e| Error::caused_by(ErrorKind::Unavailable, "attach depth notification", e);
    let left_guard = waitset.attach_notification(&left).map_err(attach)?;
    let right_guard = waitset.attach_notification(&right).map_err(attach)?;
    let done = waitset.attach_notification(&socket).map_err(attach)?;
    let (dispatch, requests) = sync_channel(1);
    let thread = std::thread::Builder::new()
        .name("depth-inference".into())
        .spawn(move || {
            infer(&Worker {
                completed,
                requests,
            })
        })
        .map_err(|e| Error::caused_by(ErrorKind::Unavailable, "start depth worker", e))?;
    let mut pending = true;
    let mut idle = false;
    let result = wait_and_process(&waitset, "depth events", |id| {
        if id.has_event_from(&done) {
            let mut byte = [0];
            if socket.blocking_receive(&mut byte).map_err(|e| {
                Error::caused_by(ErrorKind::Io, "receive depth worker notification", e)
            })? == 0
            {
                return Ok(CallbackProgression::Stop);
            }
            idle = true;
        } else if id.has_event_from(&left_guard) {
            left.drain()?;
            pending = true;
        } else if id.has_event_from(&right_guard) {
            right.drain()?;
            pending = true;
        }
        if idle && pending {
            dispatch.send(()).map_err(|e| {
                Error::caused_by(ErrorKind::Unavailable, "dispatch depth worker", e)
            })?;
            idle = false;
            pending = false;
        }
        Ok(CallbackProgression::Continue)
    });
    drop(dispatch);
    thread
        .join()
        .map_err(|_| Error::new(ErrorKind::Internal, "depth worker panicked"))??;
    result
}
