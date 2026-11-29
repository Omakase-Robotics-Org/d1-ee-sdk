//! A raw daemon-side client of a provider's services, and a provider whose
//! calls can be held, slowed or failed, for the stop-barrier tests.

#![allow(dead_code)]

use std::{
    cell::Cell,
    sync::{
        Arc, Mutex,
        atomic::{AtomicBool, AtomicU32, AtomicU64, Ordering},
    },
    time::{Duration, Instant},
};

use async_trait::async_trait;
use d1fw_ee_provider::{
    Descriptor, ErrorKind, Provider, ProviderError, ServiceNames, SetCommand, ShmRoot, State,
    TestProvider,
    contract::{
        clock,
        model::{self, Command, CommandEnvelope, CommandOutcome, Control, JointTargets},
        names as suffix, ports, wire,
    },
};
use tokio::sync::Notify;

/// The daemon instance id the raw daemon stamps on what it sends.
pub const DAEMON: u64 = 99;

pub fn names() -> ServiceNames {
    ServiceNames::new("vendor/ee/b").unwrap()
}

/// What the provider was asked, in the order the calls began and ended.
#[derive(Debug, Clone, PartialEq)]
pub enum Call {
    JointsBegin(f64),
    JointsEnd(f64),
    SetBegin(f64),
    SetEnd(f64),
    /// The `n`th `stop()` call (from 1) began.
    StopBegin(u32),
    /// The `n`th `stop()` call returned, `Ok` when true.
    StopEnd(u32, bool),
}

impl Call {
    pub const fn is_motion_begin(&self) -> bool {
        matches!(self, Self::JointsBegin(_) | Self::SetBegin(_))
    }
}

/// A one-joint provider (the test gripper's declaration) that logs every
/// call and can be told to hold the next motion call, to make every call
/// take a while, or to fail its stops.
pub struct Scripted {
    log: Arc<Mutex<Vec<(Instant, Call)>>>,
    stops: AtomicU32,
    /// Hold the next `joints` / `set` call until [`Scripted::release`].
    hold_next: AtomicBool,
    release: Notify,
    /// Hold the next `stop()` call until [`Scripted::release_stop`].
    hold_next_stop: AtomicBool,
    release_stop: Notify,
    /// How long every `joints` / `set` / `stop` call takes, milliseconds.
    pub motion_ms: AtomicU64,
    pub stop_ms: AtomicU64,
    /// How many of the next `stop()` calls fail; `u32::MAX` for every one.
    pub fail_stops: AtomicU32,
}

impl Default for Scripted {
    fn default() -> Self {
        Self {
            log: Arc::default(),
            stops: AtomicU32::new(0),
            hold_next: AtomicBool::new(false),
            release: Notify::new(),
            hold_next_stop: AtomicBool::new(false),
            release_stop: Notify::new(),
            motion_ms: AtomicU64::new(0),
            stop_ms: AtomicU64::new(0),
            fail_stops: AtomicU32::new(0),
        }
    }
}

impl Scripted {
    fn push(&self, call: Call) {
        self.log.lock().unwrap().push((Instant::now(), call));
    }

    /// Every call, in order.
    pub fn calls(&self) -> Vec<Call> {
        self.log
            .lock()
            .unwrap()
            .iter()
            .map(|(_, call)| call.clone())
            .collect()
    }

    /// The calls logged at or after `mark`.
    pub fn calls_since(&self, mark: Instant) -> Vec<Call> {
        self.log
            .lock()
            .unwrap()
            .iter()
            .filter(|(at, _)| *at >= mark)
            .map(|(_, call)| call.clone())
            .collect()
    }

    /// How many `stop()` calls began.
    pub fn stop_count(&self) -> u32 {
        self.stops.load(Ordering::SeqCst)
    }

    pub fn hold_next_motion(&self) {
        self.hold_next.store(true, Ordering::SeqCst);
    }

    pub fn release(&self) {
        self.release.notify_one();
    }

    pub fn hold_next_stop(&self) {
        self.hold_next_stop.store(true, Ordering::SeqCst);
    }

    pub fn release_stop(&self) {
        self.release_stop.notify_one();
    }

    /// How many `stop()` calls in `calls` returned `Ok`.
    pub fn stops_ended_ok(calls: &[Call]) -> usize {
        calls
            .iter()
            .filter(|call| matches!(call, Call::StopEnd(_, true)))
            .count()
    }

    /// How many `stop()` calls in `calls` began.
    pub fn stops_begun(calls: &[Call]) -> usize {
        calls
            .iter()
            .filter(|call| matches!(call, Call::StopBegin(_)))
            .count()
    }

    async fn motion(&self) {
        if self.hold_next.swap(false, Ordering::SeqCst) {
            self.release.notified().await;
        }
        let ms = self.motion_ms.load(Ordering::SeqCst);
        if ms > 0 {
            tokio::time::sleep(Duration::from_millis(ms)).await;
        }
    }

    /// Wait until `condition` holds of the log, or fail naming `what`.
    pub async fn until(&self, what: &str, wait: Duration, condition: impl Fn(&[Call]) -> bool) {
        let deadline = Instant::now() + wait;
        loop {
            if condition(&self.calls()) {
                return;
            }
            assert!(
                Instant::now() < deadline,
                "timed out waiting for {what}: {:?}",
                self.calls()
            );
            tokio::time::sleep(Duration::from_millis(2)).await;
        }
    }
}

#[async_trait]
impl Provider for Scripted {
    fn descriptor(&self) -> Descriptor {
        TestProvider::gripper_descriptor()
    }

    async fn set(&self, command: SetCommand) -> Result<(), ProviderError> {
        self.push(Call::SetBegin(command.openness));
        self.motion().await;
        self.push(Call::SetEnd(command.openness));
        Ok(())
    }

    async fn joints(&self, targets: Vec<f64>, _timestamp_us: u64) -> Result<(), ProviderError> {
        let target = targets[0];
        self.push(Call::JointsBegin(target));
        self.motion().await;
        self.push(Call::JointsEnd(target));
        Ok(())
    }

    async fn read(&self) -> Result<State, ProviderError> {
        Ok(State {
            openness: Some(1.0),
            joints: vec![1.0],
            velocity: vec![Some(0.0)],
            live: true,
            ..State::default()
        })
    }

    async fn stop(&self) -> Result<(), ProviderError> {
        let n = self.stops.fetch_add(1, Ordering::SeqCst) + 1;
        self.push(Call::StopBegin(n));
        if self.hold_next_stop.swap(false, Ordering::SeqCst) {
            self.release_stop.notified().await;
        }
        let ms = self.stop_ms.load(Ordering::SeqCst);
        if ms > 0 {
            tokio::time::sleep(Duration::from_millis(ms)).await;
        }
        let fail = self
            .fail_stops
            .fetch_update(Ordering::SeqCst, Ordering::SeqCst, |left| match left {
                0 => None,
                u32::MAX => Some(u32::MAX),
                left => Some(left - 1),
            })
            .is_ok();
        self.push(Call::StopEnd(n, !fail));
        if fail {
            Err(ProviderError::new(
                ErrorKind::Device,
                "the stop frame was not acknowledged",
            ))
        } else {
            Ok(())
        }
    }
}

/// The daemon's side of one provider's services, raw.
pub struct RawDaemon {
    descriptor: iceoryx2::port::subscriber::Subscriber<ports::Ipc, wire::Descriptor, ()>,
    state: iceoryx2::port::subscriber::Subscriber<ports::Ipc, wire::State, ()>,
    command: iceoryx2::port::client::Client<
        ports::Ipc,
        wire::CommandRequest,
        (),
        wire::CommandResponse,
        (),
    >,
    joints: iceoryx2::port::publisher::Publisher<ports::Ipc, wire::JointsCommand, ()>,
    control: iceoryx2::port::publisher::Publisher<ports::Ipc, wire::Control, ()>,
    seq: Cell<u64>,
    generation: Cell<u64>,
    target: Cell<(u64, u64)>,
    _node: iceoryx2::prelude::Node<ports::Ipc>,
}

impl RawDaemon {
    /// Open the client ports, publish the baseline `control` (stop
    /// generation 0) and wait for the provider's descriptor.
    pub async fn open(root: &ShmRoot) -> Self {
        let node = root.node("raw-daemon").unwrap();
        let names = names();
        let daemon = Self {
            descriptor: ports::open_topic::<wire::Descriptor>(
                &node,
                &names.name(suffix::DESCRIPTOR),
                ports::DESCRIPTOR_TOPIC,
            )
            .unwrap()
            .subscriber_builder()
            .create()
            .unwrap(),
            state: ports::open_topic::<wire::State>(
                &node,
                &names.name(suffix::STATE),
                ports::STATE_TOPIC,
            )
            .unwrap()
            .subscriber_builder()
            .create()
            .unwrap(),
            command: ports::open_rpc::<wire::CommandRequest, wire::CommandResponse>(
                &node,
                &names.name(suffix::COMMAND),
                ports::RPC,
            )
            .unwrap()
            .client_builder()
            .create()
            .unwrap(),
            joints: ports::open_topic::<wire::JointsCommand>(
                &node,
                &names.name(suffix::JOINTS),
                ports::JOINTS_TOPIC,
            )
            .unwrap()
            .publisher_builder()
            .create()
            .unwrap(),
            control: ports::open_topic::<wire::Control>(
                &node,
                &names.name(suffix::CONTROL),
                ports::CONTROL_TOPIC,
            )
            .unwrap()
            .publisher_builder()
            .create()
            .unwrap(),
            seq: Cell::new(0),
            generation: Cell::new(0),
            target: Cell::new((0, 0)),
            _node: node,
        };
        let deadline = Instant::now() + Duration::from_secs(5);
        loop {
            if let Ok(Some(sample)) = daemon.descriptor.receive() {
                let (_, generation) = model::Descriptor::from_wire(sample.payload()).unwrap();
                daemon
                    .target
                    .set((sample.payload().header.instance_id, generation));
                break;
            }
            assert!(Instant::now() < deadline, "no descriptor");
            tokio::time::sleep(Duration::from_millis(5)).await;
        }
        daemon.publish_control();
        tokio::time::sleep(Duration::from_millis(20)).await;
        daemon
    }

    fn header(&self) -> wire::Header {
        self.seq.set(self.seq.get() + 1);
        model::header(DAEMON, self.seq.get())
    }

    fn publish_control(&self) {
        let control = Control {
            stop_generation: self.generation.get(),
            period_ms: 100,
        }
        .to_wire(self.header());
        self.control.send_copy(control).unwrap();
    }

    /// Raise the stop generation and publish it.
    pub fn raise_stop_generation(&self) {
        self.generation.set(self.generation.get() + 1);
        self.publish_control();
    }

    /// Joint targets stamped now.
    pub fn joints(&self, target: f64) {
        self.joints_stamped(target, clock::monotonic_ns());
    }

    /// Joint targets whose issue stamp is `mono_ns`.
    pub fn joints_stamped(&self, target: f64, mono_ns: u64) {
        let (instance, generation) = self.target.get();
        let mut header = self.header();
        header.mono_ns = mono_ns;
        let message = JointTargets {
            target_instance_id: instance,
            descriptor_generation: generation,
            issued_mono_ns: 0,
            timestamp_us: self.seq.get(),
            targets: vec![target],
        }
        .to_wire(header)
        .unwrap();
        self.joints.send_copy(message).unwrap();
    }

    async fn request(&self, envelope: &CommandEnvelope) -> CommandOutcome {
        let pending = self
            .command
            .send_copy(envelope.to_wire(self.header()).unwrap())
            .unwrap();
        let deadline = Instant::now() + Duration::from_secs(10);
        loop {
            if let Some(response) = pending.receive().unwrap() {
                return model::read_command_response(response.payload()).unwrap();
            }
            assert!(Instant::now() < deadline, "no answer");
            tokio::time::sleep(Duration::from_millis(2)).await;
        }
    }

    /// A `set` to `openness`, answered.
    pub async fn set(&self, openness: f64) -> CommandOutcome {
        self.set_by(openness, clock::monotonic_ns() + 250_000_000)
            .await
    }

    /// A `set` to `openness` that must start by `start_by_mono_ns`, answered.
    pub async fn set_by(&self, openness: f64, start_by_mono_ns: u64) -> CommandOutcome {
        let (instance, generation) = self.target.get();
        self.request(&CommandEnvelope {
            target_instance_id: instance,
            descriptor_generation: generation,
            start_by_mono_ns,
            command: Command::Set(SetCommand {
                openness,
                ..SetCommand::default()
            }),
        })
        .await
    }

    /// The `stop` request alone (OP_STOP), answered.
    pub async fn stop_request(&self) -> CommandOutcome {
        self.request(&CommandEnvelope {
            target_instance_id: 0,
            descriptor_generation: 0,
            start_by_mono_ns: 0,
            command: Command::Stop,
        })
        .await
    }

    /// A stop as the daemon issues it: the generation raised and published
    /// at once, then the `stop` request.
    pub async fn stop(&self) -> CommandOutcome {
        self.raise_stop_generation();
        self.stop_request().await
    }

    /// The fault of every state published since the last call, oldest first.
    pub fn faults(&self) -> Vec<Option<String>> {
        let mut faults = Vec::new();
        while let Ok(Some(sample)) = self.state.receive() {
            let (state, _) = model::State::from_wire(sample.payload(), 1).unwrap();
            faults.push(state.fault);
        }
        faults
    }

    /// Wait until a published state's fault satisfies `condition`.
    pub async fn until_fault(
        &self,
        what: &str,
        wait: Duration,
        condition: impl Fn(&Option<String>) -> bool,
    ) -> Option<String> {
        let deadline = Instant::now() + wait;
        loop {
            if let Some(fault) = self.faults().into_iter().find(|fault| condition(fault)) {
                return fault;
            }
            assert!(Instant::now() < deadline, "timed out waiting for {what}");
            tokio::time::sleep(Duration::from_millis(5)).await;
        }
    }
}

/// The index of the first call at or after `from` satisfying `predicate`.
pub fn position_from(
    calls: &[Call],
    from: usize,
    predicate: impl Fn(&Call) -> bool,
) -> Option<usize> {
    calls
        .iter()
        .enumerate()
        .skip(from)
        .find(|(_, call)| predicate(call))
        .map(|(index, _)| index)
}
