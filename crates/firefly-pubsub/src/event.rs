//! 每个 pubsub 话题配对同名事件服务，监听者收到通知后读取数据。
//! 通知不携带数据；trace 上下文由 pubsub 用户头传递。
//! 跨语言事件 ID 为 [`EVENT_ID_SENT_SAMPLE`]；无监听者时 notify 成功返回 0。

use firefly_error::{Error, ErrorKind};
use iceoryx2::port::listener::{Listener, ListenerWaitError};
use iceoryx2::port::notifier::Notifier;
use iceoryx2::prelude::*;
use iceoryx2::service::ipc::Service;
use iceoryx2::waitset::{WaitSet, WaitSetAttachmentId, WaitSetRunError};

use crate::node::IpcNode;

/// 事件 id：「该话题有新样本」（当前唯一事件类型）。
pub const EVENT_ID_SENT_SAMPLE: usize = 0;

fn open_event(
    node: &IpcNode,
    topic: &str,
) -> Result<iceoryx2::service::port_factory::event::PortFactory<Service>, firefly_error::Error> {
    node.service_builder(&topic.try_into().map_err(|e| {
        Error::caused_by(ErrorKind::InvalidArgument, "非法话题名", e).with_context("topic", topic)
    })?)
    .event()
    .open_or_create()
    .map_err(|e| {
        Error::caused_by(ErrorKind::Unavailable, "打开/创建事件服务 失败", e)
            .with_context("topic", topic)
    })
}

/// 话题事件通知端：与发布器配对，send 成功后调用 [`Self::notify_sent_sample`]。
#[derive(Debug)]
pub struct TopicNotifier {
    notifier: Notifier<Service>,
}

impl TopicNotifier {
    /// 打开/创建话题同名 event service 的通知端。
    ///
    /// # Errors
    /// event service / notifier 创建失败。
    pub fn with_topic(node: &IpcNode, topic: &str) -> Result<Self, firefly_error::Error> {
        let notifier = open_event(node, topic)?
            .notifier_builder()
            .create()
            .map_err(|e| {
                Error::caused_by(ErrorKind::Unavailable, "创建事件通知端失败", e)
                    .with_context("topic", topic)
            })?;
        Ok(Self { notifier })
    }

    /// 通知监听者读取已发布的样本。通知失败时记录 debug 日志，订阅者仍可轮询数据。
    pub fn notify_sent_sample(&self) {
        if let Err(e) = self
            .notifier
            .notify_with_custom_event_id(EventId::new(EVENT_ID_SENT_SAMPLE))
        {
            log::debug!("事件通知失败（忽略）: {e:?}");
        }
    }
}

/// 话题事件监听端：挂进 WaitSet（notification/interval attachment）等待唤醒。
#[derive(Debug)]
pub struct TopicListener {
    listener: Listener<Service>,
}

impl TopicListener {
    /// 打开/创建话题同名 event service 的监听端。
    ///
    /// # Errors
    /// event service / listener 创建失败。
    pub fn with_topic(node: &IpcNode, topic: &str) -> Result<Self, firefly_error::Error> {
        let listener = open_event(node, topic)?
            .listener_builder()
            .create()
            .map_err(|e| {
                Error::caused_by(ErrorKind::Unavailable, "创建事件监听端失败", e)
                    .with_context("topic", topic)
            })?;
        Ok(Self { listener })
    }

    /// 排空全部未处理通知。官方纪律：WaitSet 唤醒后必须排空监听端，
    /// 否则 fd 持续可读导致 busy-loop。当前只有一种事件 id，计数即排空。
    ///
    /// # Errors
    /// 信号中断返回 `Interrupted`。监听器内部故障或契约违规返回 `Internal`。
    pub fn drain(&self) -> Result<usize, firefly_error::Error> {
        let count = self.listener.try_wait(|_| {}).map_err(drain_error)?;
        Ok(usize::try_from(count).unwrap_or(usize::MAX))
    }

    /// Wait for a publication or the caller's next scheduled task, collecting pending events.
    /// # Errors
    /// Propagates listener interruptions and transport errors.
    pub fn wait_for(&self, timeout: std::time::Duration) -> firefly_error::Result<()> {
        // The IPC socket represents timeouts in whole microseconds. Zero disables its timeout.
        if timeout.as_micros() == 0 {
            return self.drain().map(|_| ());
        }
        self.listener
            .timed_wait(|_| {}, timeout)
            .map(|_| ())
            .map_err(drain_error)
    }
}

impl FileDescriptorBased for TopicListener {
    fn file_descriptor(&self) -> &FileDescriptor {
        self.listener.file_descriptor()
    }
}

impl SynchronousMultiplexing for TopicListener {}

/// Run until the handler requests a stop, a signal arrives, or an operation fails.
///
/// # Errors
/// Returns the handler's original error or the classified [`WaitSet`] failure.
pub fn wait_and_process(
    waitset: &WaitSet<Service>,
    operation: &'static str,
    mut handle: impl FnMut(WaitSetAttachmentId<Service>) -> firefly_error::Result<CallbackProgression>,
) -> firefly_error::Result<()> {
    let mut handled = Ok(());
    let waited = waitset.wait_and_process(|id| match handle(id) {
        Ok(action) => action,
        Err(error) => {
            handled = Err(error);
            CallbackProgression::Stop
        }
    });
    handled?;
    waited.map(|_| ()).map_err(|e| {
        let kind = match e {
            WaitSetRunError::InsufficientPermissions => ErrorKind::PermissionDenied,
            WaitSetRunError::InternalError | WaitSetRunError::NoAttachments => ErrorKind::Internal,
        };
        Error::caused_by(kind, "process WaitSet events", e).with_operation(operation)
    })
}

fn drain_error(source: ListenerWaitError) -> Error {
    let kind = match source {
        ListenerWaitError::InterruptSignal => ErrorKind::Interrupted,
        ListenerWaitError::ContractViolation | ListenerWaitError::InternalFailure => {
            ErrorKind::Internal
        }
    };
    Error::caused_by(kind, "排空事件通知失败", source)
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::error::Error as _;

    #[test]
    fn elapsed_deadlines_return_without_a_publication() {
        use std::{sync::mpsc, time::Duration};

        let topic = format!("Test/ExpiredDeadline{}", std::process::id());
        let node = crate::node::create_node().unwrap();
        let notifier = TopicNotifier::with_topic(&node, &topic).unwrap();
        for deadline in [Duration::ZERO, Duration::from_nanos(999)] {
            let (ready, listening) = mpsc::channel();
            let (finished, result) = mpsc::channel();
            let topic = topic.clone();
            let worker = std::thread::spawn(move || {
                let node = crate::node::create_node().unwrap();
                let listener = TopicListener::with_topic(&node, &topic).unwrap();
                ready.send(()).unwrap();
                listener.wait_for(deadline).unwrap();
                finished.send(()).unwrap();
            });
            listening.recv().unwrap();
            let outcome = result.recv_timeout(Duration::from_secs(2));
            notifier.notify_sent_sample();
            worker.join().unwrap();
            outcome.unwrap();
        }
    }

    #[test]
    fn waitset_returns_the_handlers_original_drain_failure() {
        let waitset = WaitSetBuilder::new().create::<Service>().unwrap();
        let _timer = waitset
            .attach_interval(std::time::Duration::from_millis(1))
            .unwrap();
        let original =
            drain_error(ListenerWaitError::InternalFailure).with_context("topic", "test");
        let error =
            wait_and_process(&waitset, "wait for event", |_| Err(original.clone())).unwrap_err();
        assert_eq!(error.kind(), ErrorKind::Internal);
        assert_eq!(error.to_string(), original.to_string());
        assert_eq!(
            error.source().unwrap().downcast_ref::<ListenerWaitError>(),
            Some(&ListenerWaitError::InternalFailure)
        );
    }

    #[test]
    fn drain_preserves_failure_kind_and_source() {
        use ListenerWaitError::{ContractViolation, InternalFailure, InterruptSignal};

        for (source, kind) in [
            (InterruptSignal, ErrorKind::Interrupted),
            (ContractViolation, ErrorKind::Internal),
            (InternalFailure, ErrorKind::Internal),
        ] {
            let error = drain_error(source);
            assert_eq!(error.kind(), kind);
            assert_eq!(
                error.source().unwrap().downcast_ref::<ListenerWaitError>(),
                Some(&source)
            );
        }
    }
}
