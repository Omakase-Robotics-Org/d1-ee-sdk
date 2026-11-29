//! The iceoryx2 settings of the link-report service.
//!
//! Either side may create the service first, and iceoryx2 refuses to open a
//! service with settings incompatible with those it was created with, so the
//! daemon and the provider both open it through [`open_topic`]. The function
//! is generic over the iceoryx2 service variant: both variants share the
//! shared-memory layout and talk to each other.

use iceoryx2::{
    prelude::{Node, ServiceName, ipc},
    service::{Service, port_factory::publish_subscribe},
};

use crate::{model::LinkError, wire};

/// The iceoryx2 service variant the provider runtime uses: inter-process
/// shared memory, as `end_effector.shm/1`'s.
pub type Ipc = ipc::Service;

/// The settings of one publish-subscribe service.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct TopicSpec {
    /// Samples a late subscriber receives on the publisher's next send.
    pub history_size: usize,
    /// Samples a subscriber buffers.
    pub buffer_size: usize,
    /// Whether a full buffer drops its oldest sample instead of refusing the
    /// newest.
    pub safe_overflow: bool,
    /// Publishers the service admits: one, the side's provider.
    pub max_publishers: usize,
    /// Subscribers the service admits: the daemon and diagnostic observers.
    pub max_subscribers: usize,
}

/// `link`: never replayed (history 0: a daemon that starts takes no report
/// published before it), newest kept. A buffer of 16 holds 320 ms of
/// reports, longer than [`crate::GRACE_MS`], so a daemon that reads within
/// the grace period loses none; one that falls further behind loses the
/// oldest, which are stale by then.
pub const LINK_TOPIC: TopicSpec = TopicSpec {
    history_size: 0,
    buffer_size: 16,
    safe_overflow: true,
    max_publishers: 1,
    max_subscribers: 4,
};

/// Open (or create) the link-report service `name` (see
/// [`crate::names::service_name`]).
///
/// # Errors
///
/// [`LinkError::Invalid`] for a name iceoryx2 cannot carry;
/// [`LinkError::Transport`] when iceoryx2 refuses the service, most often
/// one that exists with another payload type or other settings.
pub fn open_topic<S: Service>(
    node: &Node<S>,
    name: &str,
) -> Result<publish_subscribe::PortFactory<S, wire::Report, ()>, LinkError> {
    let service = ServiceName::new(name).map_err(|error| {
        LinkError::Invalid(format!("invalid iceoryx2 service name {name:?}: {error:?}"))
    })?;
    node.service_builder(&service)
        .publish_subscribe::<wire::Report>()
        .history_size(LINK_TOPIC.history_size)
        .subscriber_max_buffer_size(LINK_TOPIC.buffer_size)
        .enable_safe_overflow(LINK_TOPIC.safe_overflow)
        .max_publishers(LINK_TOPIC.max_publishers)
        .max_subscribers(LINK_TOPIC.max_subscribers)
        .open_or_create()
        .map_err(|error| LinkError::Transport(format!("open topic {name}: {error:?}")))
}
