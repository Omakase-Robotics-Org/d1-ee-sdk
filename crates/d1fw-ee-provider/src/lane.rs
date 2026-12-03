//! The provider's side of `end_effector_lane.shm/1`: the direct command
//! lane, run on the port thread beside `end_effector.shm/1`'s ports.
//!
//! [`LaneRuntime`] binds the endpoint, offers the lane, takes the daemon's
//! `lane_control`, judges every datagram with the contract's [`Gate`],
//! delivers accepted targets on the same path as the daemon's `joints` (so
//! [`crate::Provider::joints`] receives both alike), stops the device when a
//! writer lapses, and echoes every verdict.

use std::{
    path::PathBuf,
    time::{Duration, Instant},
};

use d1fw_ee_lane::{
    DEFAULT_MAX_KEEPALIVE_MS, DEFAULT_SOCKET_MODE, Mode, OFFER_PERIOD_MS,
    endpoint::Endpoint,
    gate::{Event, Gate, Limits, Verdict},
    model::{EchoRecord, OfferInfo, authority_from_wire},
    monotonic_ns,
    ports::ProviderPorts,
};
use d1fw_ee_shm_contract::model::{ContractError, Descriptor, JointTargets};
use iceoryx2::prelude::Node;
use tracing::{debug, info, warn};

use d1fw_ee_shm_contract::ports::Ipc;

/// How a provider offers a direct command lane
/// (`spec/end_effector_lane.shm/1.md`).
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct LaneOptions {
    /// The socket the lane's writer sends to; on a robot
    /// [`d1fw_ee_lane::default_endpoint`] of the side.
    pub endpoint: PathBuf,
    /// The socket's mode; the contract's default lets the directory's group
    /// (`d1-ee-lane`) send.
    pub socket_mode: u32,
    /// The longest keep-alive a writer may name, milliseconds (20 to 2000).
    pub max_keepalive_ms: u32,
}

impl LaneOptions {
    /// A lane at `endpoint` with the contract's default mode and keep-alive
    /// ceiling.
    #[must_use]
    pub fn new(endpoint: impl Into<PathBuf>) -> Self {
        Self {
            endpoint: endpoint.into(),
            socket_mode: DEFAULT_SOCKET_MODE,
            max_keepalive_ms: DEFAULT_MAX_KEEPALIVE_MS,
        }
    }

    pub(crate) fn validate(&self, descriptor: &Descriptor) -> Result<(), ContractError> {
        if !descriptor.capabilities.joints {
            return Err(ContractError::Invalid(
                "a lane carries joint targets; this descriptor does not declare `joints`"
                    .to_owned(),
            ));
        }
        d1fw_ee_lane::endpoint::check_path(&self.endpoint)
            .map_err(|error| ContractError::Invalid(error.to_string()))?;
        if !(d1fw_ee_lane::MIN_KEEPALIVE_MS..=d1fw_ee_lane::MAX_KEEPALIVE_MS)
            .contains(&self.max_keepalive_ms)
        {
            return Err(ContractError::Invalid(format!(
                "max_keepalive_ms {} is outside [{}, {}]",
                self.max_keepalive_ms,
                d1fw_ee_lane::MIN_KEEPALIVE_MS,
                d1fw_ee_lane::MAX_KEEPALIVE_MS
            )));
        }
        Ok(())
    }
}

/// What the runtime must do after a lane step.
#[derive(Debug, Default)]
pub(crate) struct Outcome {
    /// Targets to deliver, the newest last.
    pub deliver: Option<JointTargets>,
    /// The writer lapsed: stop the device.
    pub stop: bool,
}

/// The lane's state on the port thread.
pub(crate) struct LaneRuntime {
    options: LaneOptions,
    endpoint: Endpoint,
    gate: Gate,
    ports: Option<ProviderPorts>,
    instance_id: u64,
    offer_seq: u64,
    echo_seq: u64,
    next_offer: Instant,
    /// The newest refusal logged, so a writer that keeps sending the same
    /// refused command is logged once.
    logged: Option<Verdict>,
}

impl LaneRuntime {
    /// Bind the endpoint. The iceoryx2 ports are opened with the rest
    /// ([`Self::open_ports`]).
    pub(crate) fn bind(
        options: LaneOptions,
        descriptor: &Descriptor,
        instance_id: u64,
    ) -> Result<Self, ContractError> {
        options.validate(descriptor)?;
        let endpoint = Endpoint::bind(&options.endpoint, options.socket_mode).map_err(|error| {
            ContractError::Transport(format!(
                "bind the lane endpoint {}: {error}",
                options.endpoint.display()
            ))
        })?;
        let limits = Limits {
            joints: descriptor
                .joints
                .iter()
                .map(|joint| (joint.min, joint.max))
                .collect(),
            max_command_hz: descriptor.capabilities.max_command_hz,
            max_keepalive_ms: options.max_keepalive_ms,
        };
        info!(
            contract = d1fw_ee_lane::CONTRACT,
            endpoint = %options.endpoint.display(),
            max_keepalive_ms = options.max_keepalive_ms,
            "end-effector provider offers a direct command lane"
        );
        Ok(Self {
            gate: Gate::new(instance_id, limits),
            options,
            endpoint,
            ports: None,
            instance_id,
            offer_seq: 0,
            echo_seq: 0,
            next_offer: Instant::now(),
            logged: None,
        })
    }

    /// Open the lane's iceoryx2 ports on `node` (again after a reopen).
    pub(crate) fn open_ports(&mut self, node: &Node<Ipc>, base: &str) -> Result<(), ContractError> {
        self.ports = Some(
            ProviderPorts::open(node, base)
                .map_err(|error| ContractError::Transport(error.to_string()))?,
        );
        self.next_offer = Instant::now();
        Ok(())
    }

    /// Give the ports up, as the rest of the services are given up.
    pub(crate) fn close_ports(&mut self) {
        self.ports = None;
    }

    /// The holder of a grant that stands against this provider now: while
    /// one stands, the daemon's `set` and `joints` are refused.
    pub(crate) fn granted_to(&self) -> Option<String> {
        self.gate
            .granted(monotonic_ns())
            .map(|grant| grant.holder.clone())
    }

    /// A stop was executed: the live grant is spent.
    pub(crate) fn stop(&mut self) {
        let events = self.gate.stop();
        self.publish(&events);
    }

    /// One wake-up of the port thread: offer, control, datagrams, ceiling,
    /// keep-alive.
    pub(crate) fn step(&mut self, generation: u64) -> Outcome {
        let now = Instant::now();
        if now >= self.next_offer {
            self.next_offer = now + Duration::from_millis(OFFER_PERIOD_MS);
            self.offer(generation);
        }
        let mut events = Vec::new();
        if let Some(ports) = &self.ports {
            match ports.controls() {
                Ok(controls) => {
                    for control in controls {
                        match authority_from_wire(&control) {
                            Ok(authority) => {
                                events.extend(self.gate.take_authority(authority, monotonic_ns()));
                            }
                            Err(error) => warn!(%error, "lane control refused"),
                        }
                    }
                }
                Err(error) => warn!(%error, "lane control receive failed"),
            }
        }
        match self.endpoint.drain() {
            Ok(datagrams) => {
                for datagram in datagrams {
                    events.extend(self.gate.receive(&datagram, monotonic_ns()));
                }
            }
            Err(error) => warn!(%error, "lane endpoint receive failed"),
        }
        events.extend(self.gate.poll(monotonic_ns()));
        self.publish(&events);
        let mut outcome = Outcome::default();
        for event in events {
            match event {
                Event::Deliver(command) => {
                    outcome.deliver = Some(JointTargets {
                        target_instance_id: self.instance_id,
                        descriptor_generation: generation,
                        issued_mono_ns: command.mono_ns,
                        timestamp_us: command.timestamp_us,
                        targets: command.targets().to_vec(),
                    });
                    outcome.stop = false;
                }
                Event::Lapsed(_) => {
                    outcome.deliver = None;
                    outcome.stop = true;
                }
                Event::Refused(..) => {}
            }
        }
        outcome
    }

    fn offer(&mut self, generation: u64) {
        let Some(ports) = &self.ports else {
            return;
        };
        self.offer_seq += 1;
        let offer = OfferInfo {
            instance_id: self.instance_id,
            descriptor_generation: generation,
            modes: vec![Mode::Joints],
            max_keepalive_ms: self.options.max_keepalive_ms,
            endpoint: self.options.endpoint.display().to_string(),
            mono_ns: 0,
        };
        if let Err(error) = ports.offer(&offer, self.offer_seq) {
            warn!(%error, "lane offer publish failed");
        }
    }

    fn publish(&mut self, events: &[Event]) {
        for event in events {
            let record = EchoRecord::of(event);
            match event {
                Event::Deliver(_) => self.logged = None,
                Event::Lapsed(command) => info!(
                    generation = command.generation,
                    keepalive_ms = command.keepalive_ms,
                    "lane writer sent nothing within its keep-alive; stopping the device"
                ),
                Event::Refused(_, verdict, error) => {
                    if self.logged != Some(*verdict) {
                        self.logged = Some(*verdict);
                        info!(verdict = verdict.as_str(), ?error, "lane command refused");
                    } else {
                        debug!(verdict = verdict.as_str(), "lane command refused");
                    }
                }
            }
            if let Some(ports) = &self.ports {
                self.echo_seq += 1;
                if let Err(error) = ports.echo(&record, self.instance_id, self.echo_seq) {
                    debug!(%error, "lane echo publish failed");
                }
            }
        }
    }
}
