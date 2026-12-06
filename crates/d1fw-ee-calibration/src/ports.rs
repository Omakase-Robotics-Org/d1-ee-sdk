//! The iceoryx2 settings of the calibration's two services, and the ports
//! each side opens.
//!
//! Either side may create a service first, and iceoryx2 refuses an open
//! whose settings differ from the creator's, so both sides open them through
//! [`open_report`] and [`open_request`]. The node is the caller's, built
//! from the shared-memory root and prefix of `end_effector.shm/1`.

use std::fmt::Debug;

use iceoryx2::{
    active_request::ActiveRequest,
    pending_response::PendingResponse,
    port::{client::Client, publisher::Publisher, server::Server, subscriber::Subscriber},
    prelude::{Node, ServiceName, ipc},
    service::port_factory::{publish_subscribe, request_response},
};

use crate::{model::CalibrationError, names, wire};

/// The iceoryx2 service variant: inter-process shared memory.
pub type Ipc = ipc::Service;

/// The settings of the report topic.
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

/// `calibration`: latched (history 1), newest kept.
pub const REPORT_TOPIC: TopicSpec = TopicSpec {
    history_size: 1,
    buffer_size: 2,
    safe_overflow: true,
    max_publishers: 1,
    max_subscribers: 4,
};

/// The settings of the request service.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct RpcSpec {
    /// Servers the service admits: one, the provider.
    pub max_servers: usize,
    /// Clients the service admits: the daemon and one diagnostic client.
    pub max_clients: usize,
    /// Requests one client may have in flight.
    pub max_active_requests_per_client: usize,
    /// Responses buffered per request.
    pub max_response_buffer_size: usize,
}

/// `calibration_request`: `end_effector.shm/1`'s request settings. Neither
/// direction overflows safely: a request or an answer is never dropped
/// silently.
pub const REQUEST_RPC: RpcSpec = RpcSpec {
    max_servers: 1,
    max_clients: 2,
    max_active_requests_per_client: 4,
    max_response_buffer_size: 2,
};

/// The report topic's port factory.
pub type ReportTopic = publish_subscribe::PortFactory<Ipc, wire::Report, ()>;

/// The request service's port factory.
pub type RequestService = request_response::PortFactory<Ipc, wire::Request, (), wire::Response, ()>;

/// A request the provider received and has not answered yet. Not `Send`:
/// it stays on the thread that received it.
pub type ActiveCalibrationRequest = ActiveRequest<Ipc, wire::Request, (), wire::Response, ()>;

/// A request the daemon sent, awaiting its answer.
pub type PendingCalibration = PendingResponse<Ipc, wire::Request, (), wire::Response, ()>;

fn service(base: &str, suffix: &str) -> Result<(String, ServiceName), CalibrationError> {
    let name = names::service_name(base, suffix);
    let service = ServiceName::new(&name).map_err(|error| {
        CalibrationError::Invalid(format!("invalid iceoryx2 service name {name:?}: {error:?}"))
    })?;
    Ok((name, service))
}

/// Open (or create) the report topic of the side `base`.
///
/// # Errors
///
/// [`CalibrationError::Invalid`] for a name iceoryx2 cannot carry;
/// [`CalibrationError::Transport`] when iceoryx2 refuses the service.
pub fn open_report(node: &Node<Ipc>, base: &str) -> Result<ReportTopic, CalibrationError> {
    let (name, service) = service(base, names::REPORT)?;
    let spec = REPORT_TOPIC;
    node.service_builder(&service)
        .publish_subscribe::<wire::Report>()
        .history_size(spec.history_size)
        .subscriber_max_buffer_size(spec.buffer_size)
        .enable_safe_overflow(spec.safe_overflow)
        .max_publishers(spec.max_publishers)
        .max_subscribers(spec.max_subscribers)
        .open_or_create()
        .map_err(|error| CalibrationError::Transport(format!("open topic {name}: {error:?}")))
}

/// Open (or create) the request service of the side `base`.
///
/// # Errors
///
/// As [`open_report`].
pub fn open_request(node: &Node<Ipc>, base: &str) -> Result<RequestService, CalibrationError> {
    let (name, service) = service(base, names::REQUEST)?;
    let spec = REQUEST_RPC;
    node.service_builder(&service)
        .request_response::<wire::Request, wire::Response>()
        .max_servers(spec.max_servers)
        .max_clients(spec.max_clients)
        .max_active_requests_per_client(spec.max_active_requests_per_client)
        .max_response_buffer_size(spec.max_response_buffer_size)
        .enable_safe_overflow_for_requests(false)
        .enable_safe_overflow_for_responses(false)
        .open_or_create()
        .map_err(|error| CalibrationError::Transport(format!("open service {name}: {error:?}")))
}

fn transport(what: &str, error: impl Debug) -> CalibrationError {
    CalibrationError::Transport(format!("{what}: {error:?}"))
}

/// The provider's side: publisher of the report, server of the requests.
pub struct ProviderPorts {
    report: Publisher<Ipc, wire::Report, ()>,
    request: Server<Ipc, wire::Request, (), wire::Response, ()>,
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
    /// As [`open_report`]; [`CalibrationError::Transport`] when a port
    /// cannot be created (another provider serves this side).
    pub fn open(node: &Node<Ipc>, base: &str) -> Result<Self, CalibrationError> {
        let report = open_report(node, base)?
            .publisher_builder()
            .create()
            .map_err(|error| transport("create the calibration report publisher", error))?;
        let request = open_request(node, base)?
            .server_builder()
            .create()
            .map_err(|error| transport("create the calibration request server", error))?;
        Ok(Self { report, request })
    }

    /// Publish a report.
    ///
    /// # Errors
    ///
    /// When iceoryx2 refuses it.
    pub fn report(&self, report: wire::Report) -> Result<(), CalibrationError> {
        self.report
            .send_copy(report)
            .map(|_| ())
            .map_err(|error| transport("publish the calibration report", error))
    }

    /// The next request waiting, if any.
    ///
    /// # Errors
    ///
    /// When iceoryx2 fails the receive.
    pub fn receive(&self) -> Result<Option<ActiveCalibrationRequest>, CalibrationError> {
        self.request
            .receive()
            .map_err(|error| transport("receive a calibration request", error))
    }
}

/// The daemon's side: subscriber of the report, client of the requests.
pub struct DaemonPorts {
    report: Subscriber<Ipc, wire::Report, ()>,
    request: Client<Ipc, wire::Request, (), wire::Response, ()>,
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
    /// As [`open_report`].
    pub fn open(node: &Node<Ipc>, base: &str) -> Result<Self, CalibrationError> {
        let report = open_report(node, base)?
            .subscriber_builder()
            .create()
            .map_err(|error| transport("create the calibration report subscriber", error))?;
        let request = open_request(node, base)?
            .client_builder()
            .create()
            .map_err(|error| transport("create the calibration request client", error))?;
        Ok(Self { report, request })
    }

    /// The newest report waiting, if any arrived since the last call.
    ///
    /// # Errors
    ///
    /// When iceoryx2 fails the receive.
    pub fn report(&self) -> Result<Option<wire::Report>, CalibrationError> {
        let mut newest = None;
        while let Some(sample) = self
            .report
            .receive()
            .map_err(|error| transport("receive the calibration report", error))?
        {
            newest = Some(*sample.payload());
        }
        Ok(newest)
    }

    /// Send a request. `Ok(None)` when no provider serves the request
    /// service.
    ///
    /// # Errors
    ///
    /// When iceoryx2 refuses the send.
    pub fn send(
        &self,
        request: wire::Request,
    ) -> Result<Option<PendingCalibration>, CalibrationError> {
        let pending = self
            .request
            .send_copy(request)
            .map_err(|error| transport("send a calibration request", error))?;
        Ok((pending.number_of_server_connections() > 0).then_some(pending))
    }
}
