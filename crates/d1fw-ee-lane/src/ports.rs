//! The iceoryx2 settings of the lane's three services, and the ports each
//! side opens.
//!
//! Either side may create a service first, and iceoryx2 refuses an open
//! whose settings differ from the creator's, so both sides open them through
//! [`open_topic`]. The node is the caller's, built from the shared-memory
//! root and prefix of `end_effector.shm/1`.

use std::fmt::Debug;

use iceoryx2::{
    port::{publisher::Publisher, subscriber::Subscriber},
    prelude::{Node, ServiceName, ZeroCopySend, ipc},
    service::port_factory::publish_subscribe,
};

use crate::{
    model::{EchoRecord, LaneError, OfferInfo},
    names, wire,
};

/// The iceoryx2 service variant: inter-process shared memory.
pub type Ipc = ipc::Service;

/// The settings of one publish-subscribe service.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct TopicSpec {
    /// Samples a late subscriber receives on the publisher's next send.
    pub history_size: usize,
    /// Samples a subscriber buffers.
    pub buffer_size: usize,
    /// Whether a full buffer drops its oldest sample.
    pub safe_overflow: bool,
    /// Publishers the service admits.
    pub max_publishers: usize,
    /// Subscribers the service admits.
    pub max_subscribers: usize,
}

/// `lane_offer` and `lane_control`: latched (history 1), newest kept.
pub const LATCHED_TOPIC: TopicSpec = TopicSpec {
    history_size: 1,
    buffer_size: 2,
    safe_overflow: true,
    max_publishers: 1,
    max_subscribers: 4,
};

/// `lane_echo`: never replayed; a buffer of 64 holds more than half a second
/// of verdicts at 100 Hz, so a reader that polls every few milliseconds
/// loses none.
pub const ECHO_TOPIC: TopicSpec = TopicSpec {
    history_size: 0,
    buffer_size: 64,
    safe_overflow: true,
    max_publishers: 1,
    max_subscribers: 4,
};

/// A topic's port factory.
pub type Topic<T> = publish_subscribe::PortFactory<Ipc, T, ()>;

/// Open (or create) the topic `suffix` under `base` with `spec`.
///
/// # Errors
///
/// [`LaneError::Invalid`] for a name iceoryx2 cannot carry;
/// [`LaneError::Transport`] when iceoryx2 refuses the service.
pub fn open_topic<T: Debug + ZeroCopySend>(
    node: &Node<Ipc>,
    base: &str,
    suffix: &str,
    spec: TopicSpec,
) -> Result<Topic<T>, LaneError> {
    let name = names::service_name(base, suffix);
    let service = ServiceName::new(&name).map_err(|error| {
        LaneError::Invalid(format!("invalid iceoryx2 service name {name:?}: {error:?}"))
    })?;
    node.service_builder(&service)
        .publish_subscribe::<T>()
        .history_size(spec.history_size)
        .subscriber_max_buffer_size(spec.buffer_size)
        .enable_safe_overflow(spec.safe_overflow)
        .max_publishers(spec.max_publishers)
        .max_subscribers(spec.max_subscribers)
        .open_or_create()
        .map_err(|error| LaneError::Transport(format!("open topic {name}: {error:?}")))
}

fn transport(what: &str, error: impl Debug) -> LaneError {
    LaneError::Transport(format!("{what}: {error:?}"))
}

/// Drain `subscriber`, keeping the newest payload.
fn newest<T: Debug + ZeroCopySend + Copy>(
    subscriber: &Subscriber<Ipc, T, ()>,
) -> Result<Option<T>, LaneError> {
    let mut newest = None;
    while let Some(sample) = subscriber
        .receive()
        .map_err(|error| transport("receive", error))?
    {
        newest = Some(*sample.payload());
    }
    Ok(newest)
}

/// The provider's side: publisher of the offer and the echo, subscriber of
/// the control.
pub struct ProviderPorts {
    offer: Publisher<Ipc, wire::Offer, ()>,
    control: Subscriber<Ipc, wire::Control, ()>,
    echo: Publisher<Ipc, wire::Echo, ()>,
}

impl Debug for ProviderPorts {
    fn fmt(&self, formatter: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        formatter
            .debug_struct("ProviderPorts")
            .finish_non_exhaustive()
    }
}

impl ProviderPorts {
    /// Open the provider's ports of the side `base`.
    ///
    /// # Errors
    ///
    /// As [`open_topic`]; [`LaneError::Transport`] when a publisher cannot
    /// be created (another provider offers this side's lane).
    pub fn open(node: &Node<Ipc>, base: &str) -> Result<Self, LaneError> {
        let offer = open_topic::<wire::Offer>(node, base, names::OFFER, LATCHED_TOPIC)?
            .publisher_builder()
            .create()
            .map_err(|error| transport("create the lane offer publisher", error))?;
        let control = open_topic::<wire::Control>(node, base, names::CONTROL, LATCHED_TOPIC)?
            .subscriber_builder()
            .create()
            .map_err(|error| transport("create the lane control subscriber", error))?;
        let echo = open_topic::<wire::Echo>(node, base, names::ECHO, ECHO_TOPIC)?
            .publisher_builder()
            .create()
            .map_err(|error| transport("create the lane echo publisher", error))?;
        Ok(Self {
            offer,
            control,
            echo,
        })
    }

    /// Publish an offer.
    ///
    /// # Errors
    ///
    /// When the offer does not encode or iceoryx2 refuses it.
    pub fn offer(&self, offer: &OfferInfo, seq: u64) -> Result<(), LaneError> {
        self.offer
            .send_copy(offer.to_wire(seq)?)
            .map(|_| ())
            .map_err(|error| transport("publish the lane offer", error))
    }

    /// Every control sample waiting, oldest first.
    ///
    /// # Errors
    ///
    /// When iceoryx2 fails the receive.
    pub fn controls(&self) -> Result<Vec<wire::Control>, LaneError> {
        let mut controls = Vec::new();
        while let Some(sample) = self
            .control
            .receive()
            .map_err(|error| transport("receive the lane control", error))?
        {
            controls.push(*sample.payload());
        }
        Ok(controls)
    }

    /// Publish an echo.
    ///
    /// # Errors
    ///
    /// When iceoryx2 refuses it.
    pub fn echo(&self, echo: &EchoRecord, instance_id: u64, seq: u64) -> Result<(), LaneError> {
        self.echo
            .send_copy(echo.to_wire(instance_id, seq))
            .map(|_| ())
            .map_err(|error| transport("publish the lane echo", error))
    }
}

/// The daemon's side: publisher of the control, subscriber of the offer and
/// the echo. An observer that only reads the echo (a recorder) opens
/// [`EchoReader`] instead.
pub struct DaemonPorts {
    offer: Subscriber<Ipc, wire::Offer, ()>,
    control: Publisher<Ipc, wire::Control, ()>,
    echo: Subscriber<Ipc, wire::Echo, ()>,
}

impl Debug for DaemonPorts {
    fn fmt(&self, formatter: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        formatter
            .debug_struct("DaemonPorts")
            .finish_non_exhaustive()
    }
}

impl DaemonPorts {
    /// Open the daemon's ports of the side `base`.
    ///
    /// # Errors
    ///
    /// As [`open_topic`]; [`LaneError::Transport`] when the control
    /// publisher cannot be created (another daemon binds this side).
    pub fn open(node: &Node<Ipc>, base: &str) -> Result<Self, LaneError> {
        let offer = open_topic::<wire::Offer>(node, base, names::OFFER, LATCHED_TOPIC)?
            .subscriber_builder()
            .create()
            .map_err(|error| transport("create the lane offer subscriber", error))?;
        let control = open_topic::<wire::Control>(node, base, names::CONTROL, LATCHED_TOPIC)?
            .publisher_builder()
            .create()
            .map_err(|error| transport("create the lane control publisher", error))?;
        let echo = open_topic::<wire::Echo>(node, base, names::ECHO, ECHO_TOPIC)?
            .subscriber_builder()
            .create()
            .map_err(|error| transport("create the lane echo subscriber", error))?;
        Ok(Self {
            offer,
            control,
            echo,
        })
    }

    /// Publish a control sample.
    ///
    /// # Errors
    ///
    /// When iceoryx2 refuses it.
    pub fn control(&self, control: wire::Control) -> Result<(), LaneError> {
        self.control
            .send_copy(control)
            .map(|_| ())
            .map_err(|error| transport("publish the lane control", error))
    }

    /// The newest offer waiting, if any arrived since the last call.
    ///
    /// # Errors
    ///
    /// When iceoryx2 fails the receive.
    pub fn offer(&self) -> Result<Option<wire::Offer>, LaneError> {
        newest(&self.offer)
    }

    /// Every echo waiting, oldest first.
    ///
    /// # Errors
    ///
    /// When iceoryx2 fails the receive.
    pub fn echoes(&self) -> Result<Vec<wire::Echo>, LaneError> {
        let mut echoes = Vec::new();
        while let Some(sample) = self
            .echo
            .receive()
            .map_err(|error| transport("receive the lane echo", error))?
        {
            echoes.push(*sample.payload());
        }
        Ok(echoes)
    }
}

/// An observer of a side's echo: what a recorder opens to take the commanded
/// targets where they take effect.
pub struct EchoReader {
    echo: Subscriber<Ipc, wire::Echo, ()>,
}

impl Debug for EchoReader {
    fn fmt(&self, formatter: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        formatter.debug_struct("EchoReader").finish_non_exhaustive()
    }
}

impl EchoReader {
    /// Subscribe to the echo of the side `base`.
    ///
    /// # Errors
    ///
    /// As [`open_topic`].
    pub fn open(node: &Node<Ipc>, base: &str) -> Result<Self, LaneError> {
        let echo = open_topic::<wire::Echo>(node, base, names::ECHO, ECHO_TOPIC)?
            .subscriber_builder()
            .create()
            .map_err(|error| transport("create the lane echo subscriber", error))?;
        Ok(Self { echo })
    }

    /// Every echo waiting, decoded, oldest first; one that does not decode
    /// is skipped.
    ///
    /// # Errors
    ///
    /// When iceoryx2 fails the receive.
    pub fn records(&self) -> Result<Vec<EchoRecord>, LaneError> {
        let mut records = Vec::new();
        while let Some(sample) = self
            .echo
            .receive()
            .map_err(|error| transport("receive the lane echo", error))?
        {
            if let Ok(record) = EchoRecord::from_wire(sample.payload()) {
                records.push(record);
            }
        }
        Ok(records)
    }
}
