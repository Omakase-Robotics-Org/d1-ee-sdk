//! The daemon's side of `end_effector_link.shm/1` for a provider's tests:
//! a subscriber of one side's link reports that judges every sample the
//! way the daemon does (`spec/end_effector_link.shm/1.md` §5.1) and keeps
//! what it saw.

use std::{
    sync::{
        Arc, Mutex, PoisonError,
        atomic::{AtomicBool, Ordering},
        mpsc,
    },
    thread::JoinHandle,
    time::Duration,
};

use d1fw_ee_link_contract::{
    model::{Accepted, Sample, check_received},
    names as link_names, ports as link_ports,
};
use d1fw_ee_shm_contract::{
    clock, model,
    names::{self, ServiceNames},
    ports,
    root::ShmRoot,
};

/// How often the monitor polls its subscribers.
const POLL: Duration = Duration::from_millis(1);

/// A link report the monitor accepted.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct Received {
    /// The monitor's `CLOCK_MONOTONIC` when it took the sample.
    pub receipt_mono_ns: u64,
    /// The decoded sample.
    pub sample: Sample,
}

#[derive(Debug, Default)]
struct Log {
    received: Vec<Received>,
    rejected: Vec<String>,
    descriptor: Option<model::Descriptor>,
}

/// One side's link reports and descriptor, watched from a thread of its
/// own until dropped.
///
/// A sample that arrives before any descriptor is skipped: no side is bound
/// yet. Every later sample passes [`Sample::from_wire`] and then
/// [`check_received`]
/// against the side's newest descriptor (its instance and generation) and
/// the previous accepted sample, or is recorded as rejected with the
/// reason; a rejection, like a new instance or generation, starts the
/// in-order checks afresh, as the daemon's clear does.
#[derive(Debug)]
pub struct LinkMonitor {
    log: Arc<Mutex<Log>>,
    stop: Arc<AtomicBool>,
    thread: Option<JoinHandle<()>>,
}

fn lock(log: &Mutex<Log>) -> std::sync::MutexGuard<'_, Log> {
    log.lock().unwrap_or_else(PoisonError::into_inner)
}

type DescriptorSubscriber =
    iceoryx2::port::subscriber::Subscriber<ports::Ipc, d1fw_ee_shm_contract::wire::Descriptor, ()>;
type LinkSubscriber = iceoryx2::port::subscriber::Subscriber<
    link_ports::Ipc,
    d1fw_ee_link_contract::wire::Report,
    (),
>;

struct Watch {
    descriptor: DescriptorSubscriber,
    link: LinkSubscriber,
    accepted: Option<Accepted>,
    previous: Option<Sample>,
    // Declared last: the node must outlive its ports.
    _node: iceoryx2::prelude::Node<ports::Ipc>,
}

impl Watch {
    fn open(root: &ShmRoot, names: &ServiceNames) -> Result<Self, String> {
        let node = root
            .node("ee-link-monitor")
            .map_err(|error| error.to_string())?;
        let descriptor = ports::open_topic::<d1fw_ee_shm_contract::wire::Descriptor>(
            &node,
            &names.name(names::DESCRIPTOR),
            ports::DESCRIPTOR_TOPIC,
        )
        .map_err(|error| error.to_string())?
        .subscriber_builder()
        .create()
        .map_err(|error| format!("the descriptor subscriber: {error:?}"))?;
        let link = link_ports::open_topic(&node, &link_names::service_name(names.base()))
            .map_err(|error| error.to_string())?
            .subscriber_builder()
            .create()
            .map_err(|error| format!("the link subscriber: {error:?}"))?;
        Ok(Self {
            descriptor,
            link,
            accepted: None,
            previous: None,
            _node: node,
        })
    }

    fn take_descriptors(&mut self, log: &Mutex<Log>) {
        while let Ok(Some(sample)) = self.descriptor.receive() {
            let Ok((descriptor, generation)) = model::Descriptor::from_wire(sample.payload())
            else {
                continue;
            };
            let accepted = Accepted {
                instance_id: sample.payload().header.instance_id,
                descriptor_generation: generation,
            };
            if self.accepted != Some(accepted) {
                self.accepted = Some(accepted);
                self.previous = None;
            }
            lock(log).descriptor = Some(descriptor);
        }
    }

    fn judge(&mut self, message: &d1fw_ee_link_contract::wire::Report, log: &Mutex<Log>) {
        let receipt_mono_ns = clock::monotonic_ns();
        let sample = match Sample::from_wire(message) {
            Ok(sample) => sample,
            Err(violation) => {
                self.reject(violation.to_string(), log);
                return;
            }
        };
        let carried = Accepted {
            instance_id: sample.instance_id,
            descriptor_generation: sample.descriptor_generation,
        };
        if self.accepted != Some(carried) {
            // The descriptor of a new instance or generation may have been
            // published after this poll took the descriptors.
            self.take_descriptors(log);
        }
        let Some(accepted) = self.accepted else {
            // No side is bound yet (a late subscriber of the latched
            // descriptor gets it at the provider's next republish): there is
            // nothing to judge the sample against and nothing to clear.
            return;
        };
        match check_received(&sample, self.previous.as_ref(), accepted, receipt_mono_ns) {
            Ok(()) => {
                self.previous = Some(sample.clone());
                lock(log).received.push(Received {
                    receipt_mono_ns,
                    sample,
                });
            }
            Err(violation) => self.reject(violation.to_string(), log),
        }
    }

    fn reject(&mut self, why: String, log: &Mutex<Log>) {
        self.previous = None;
        lock(log).rejected.push(why);
    }

    fn run(mut self, log: &Mutex<Log>, stop: &AtomicBool) {
        while !stop.load(Ordering::Relaxed) {
            self.take_descriptors(log);
            while let Ok(Some(sample)) = self.link.receive() {
                self.judge(sample.payload(), log);
            }
            std::thread::sleep(POLL);
        }
    }
}

impl LinkMonitor {
    /// Watch the side bound at `base` under `root`. The provider may start
    /// before or after.
    ///
    /// # Errors
    ///
    /// A malformed `base`, or iceoryx2 refusing the node or a service.
    pub fn open(root: &ShmRoot, base: &str) -> Result<Self, String> {
        let names = ServiceNames::new(base).map_err(|error| error.to_string())?;
        let log = Arc::new(Mutex::new(Log::default()));
        let stop = Arc::new(AtomicBool::new(false));
        let (ready, opened) = mpsc::channel();
        let thread = {
            let root = root.clone();
            let log = Arc::clone(&log);
            let stop = Arc::clone(&stop);
            std::thread::Builder::new()
                .name("ee-link-monitor".to_owned())
                .spawn(move || match Watch::open(&root, &names) {
                    Ok(watch) => {
                        let _ = ready.send(Ok(()));
                        watch.run(&log, &stop);
                    }
                    Err(error) => {
                        let _ = ready.send(Err(error));
                    }
                })
                .map_err(|error| format!("spawn the link monitor: {error}"))?
        };
        opened
            .recv()
            .map_err(|_| "the link monitor ended before it was ready".to_owned())??;
        Ok(Self {
            log,
            stop,
            thread: Some(thread),
        })
    }

    /// Every sample accepted so far, oldest first.
    #[must_use]
    pub fn received(&self) -> Vec<Received> {
        lock(&self.log).received.clone()
    }

    /// Why each refused sample was refused, oldest first.
    #[must_use]
    pub fn rejected(&self) -> Vec<String> {
        lock(&self.log).rejected.clone()
    }

    /// The side's newest descriptor.
    #[must_use]
    pub fn descriptor(&self) -> Option<model::Descriptor> {
        lock(&self.log).descriptor.clone()
    }
}

impl Drop for LinkMonitor {
    fn drop(&mut self) {
        self.stop.store(true, Ordering::Relaxed);
        if let Some(thread) = self.thread.take() {
            let _ = thread.join();
        }
    }
}
