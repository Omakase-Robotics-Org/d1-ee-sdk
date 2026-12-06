//! The daemon's side of `end_effector_lane.shm/1`, for a provider's tests.
//!
//! [`LaneDaemon`] publishes a side's `lane_control` on the contract's period
//! from a thread of its own, grants and revokes the lane, raises the latch
//! and the stop generation, goes silent on demand, and records the
//! provider's offers and every echo. [`crate::conformance::lane`] drives a
//! provider through every rule of the contract with it.

use std::{
    sync::{
        Arc, Mutex,
        atomic::{AtomicBool, Ordering},
    },
    time::{Duration, Instant},
};

use d1fw_ee_lane::{
    CONTROL_PERIOD_MS, Mode, OFFER_STALE_MS,
    gate::{Authority, Grant},
    model::{EchoRecord, OfferInfo, control_to_wire},
    ports::DaemonPorts,
    random_nonzero,
    sender::Ticket,
};
use d1fw_ee_shm_contract::root::ShmRoot;
use tracing::warn;

/// A grant as a writer receives it.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct LaneGrant {
    /// What the writer stamps its commands with (keep-alive 200 ms).
    pub ticket: Ticket,
    /// The provider's endpoint.
    pub endpoint: String,
}

#[derive(Debug)]
struct Inner {
    authority: Authority,
    publish_now: bool,
    silent: bool,
    offer: Option<(OfferInfo, Instant)>,
    echoes: Vec<EchoRecord>,
    error: Option<String>,
}

/// One side's lane control, as the daemon publishes it.
#[derive(Debug)]
pub struct LaneDaemon {
    inner: Arc<Mutex<Inner>>,
    stop: Arc<AtomicBool>,
    thread: Option<std::thread::JoinHandle<()>>,
}

impl LaneDaemon {
    /// Publish the lane control of the side `base` under `root`.
    ///
    /// # Panics
    ///
    /// When the node or the ports cannot be created.
    #[must_use]
    pub fn start(root: &ShmRoot, base: &str) -> Self {
        let inner = Arc::new(Mutex::new(Inner {
            authority: Authority {
                daemon_instance_id: random_nonzero(),
                generation: 0,
                kill_latched: false,
                grant: None,
                stop_generation: 0,
            },
            publish_now: true,
            silent: false,
            offer: None,
            echoes: Vec::new(),
            error: None,
        }));
        let stop = Arc::new(AtomicBool::new(false));
        let (ready, opened) = std::sync::mpsc::channel();
        let thread = {
            let inner = Arc::clone(&inner);
            let stop = Arc::clone(&stop);
            let root = root.clone();
            let base = base.to_owned();
            std::thread::Builder::new()
                .name("lane-daemon".to_owned())
                .spawn(move || run(&root, &base, &inner, &stop, &ready))
                .expect("spawn the lane daemon thread")
        };
        opened
            .recv()
            .expect("the lane daemon thread answers")
            .expect("open the lane daemon's ports");
        Self {
            inner,
            stop,
            thread: Some(thread),
        }
    }

    fn with<T>(&self, f: impl FnOnce(&mut Inner) -> T) -> T {
        f(&mut self.inner.lock().expect("lane daemon lock"))
    }

    /// The newest offer no older than the contract's stale threshold.
    #[must_use]
    pub fn offer(&self) -> Option<OfferInfo> {
        self.with(|inner| {
            inner
                .offer
                .as_ref()
                .filter(|(_, seen)| seen.elapsed() <= Duration::from_millis(OFFER_STALE_MS))
                .map(|(offer, _)| offer.clone())
        })
    }

    /// Wait up to `wait` for an offer.
    ///
    /// # Panics
    ///
    /// When none arrives.
    pub async fn until_offered(&self, wait: Duration) -> OfferInfo {
        let deadline = Instant::now() + wait;
        loop {
            if let Some(offer) = self.offer() {
                return offer;
            }
            assert!(Instant::now() < deadline, "no lane offer within {wait:?}");
            tokio::time::sleep(Duration::from_millis(5)).await;
        }
    }

    /// The authority being published.
    #[must_use]
    pub fn authority(&self) -> Authority {
        self.with(|inner| inner.authority.clone())
    }

    /// Grant the lane to `holder` against the newest offer: a new token and
    /// the next generation.
    ///
    /// # Panics
    ///
    /// Without an offer.
    #[must_use]
    pub fn grant(&self, holder: &str) -> LaneGrant {
        let offer = self.offer().expect("a lane offer to grant against");
        self.with(|inner| {
            let lane_token = random_nonzero();
            inner.authority.generation += 1;
            inner.authority.grant = Some(Grant {
                lane_token,
                target_instance_id: offer.instance_id,
                mode: Mode::Joints,
                holder: holder.to_owned(),
            });
            inner.publish_now = true;
            LaneGrant {
                ticket: Ticket {
                    generation: inner.authority.generation,
                    lane_token,
                    keepalive_ms: 200,
                },
                endpoint: offer.endpoint.clone(),
            }
        })
    }

    /// Withdraw the grant: the next generation, nobody holding.
    pub fn revoke(&self) {
        self.with(|inner| {
            inner.authority.generation += 1;
            inner.authority.grant = None;
            inner.publish_now = true;
        });
    }

    /// Set or clear the latch bit, without touching the grant.
    pub fn set_latched(&self, latched: bool) {
        self.with(|inner| {
            inner.authority.kill_latched = latched;
            inner.publish_now = true;
        });
    }

    /// Raise the stop generation, without touching the grant.
    pub fn raise_stop(&self) {
        self.with(|inner| {
            inner.authority.stop_generation += 1;
            inner.publish_now = true;
        });
    }

    /// What the daemon does on a soft kill: revoke, latch, raise the stop
    /// generation, publish at once.
    pub fn soft_kill(&self) {
        self.with(|inner| {
            inner.authority.generation += 1;
            inner.authority.grant = None;
            inner.authority.kill_latched = true;
            inner.authority.stop_generation += 1;
            inner.publish_now = true;
        });
    }

    /// Stop (`true`) or resume publishing the control.
    pub fn set_silent(&self, silent: bool) {
        self.with(|inner| {
            inner.silent = silent;
            inner.publish_now = true;
        });
    }

    /// Every echo received so far.
    #[must_use]
    pub fn echoes(&self) -> Vec<EchoRecord> {
        self.with(|inner| inner.echoes.clone())
    }

    /// Wait up to `wait` for the echo of the command `sender_seq` of the
    /// writer `sender_instance_id`.
    pub async fn verdict(
        &self,
        sender_instance_id: u64,
        sender_seq: u64,
        wait: Duration,
    ) -> Option<EchoRecord> {
        let deadline = Instant::now() + wait;
        loop {
            let found = self.with(|inner| {
                inner
                    .echoes
                    .iter()
                    .rev()
                    .find(|echo| {
                        echo.sender_instance_id == sender_instance_id
                            && echo.sender_seq == sender_seq
                    })
                    .cloned()
            });
            if found.is_some() || Instant::now() >= deadline {
                return found;
            }
            tokio::time::sleep(Duration::from_millis(2)).await;
        }
    }

    /// The first error the thread met, if any.
    #[must_use]
    pub fn error(&self) -> Option<String> {
        self.with(|inner| inner.error.clone())
    }
}

impl Drop for LaneDaemon {
    fn drop(&mut self) {
        self.stop.store(true, Ordering::Relaxed);
        if let Some(thread) = self.thread.take() {
            let _ = thread.join();
        }
    }
}

fn run(
    root: &ShmRoot,
    base: &str,
    inner: &Mutex<Inner>,
    stop: &AtomicBool,
    ready: &std::sync::mpsc::Sender<Result<(), String>>,
) {
    let opened = root
        .node("lane-daemon")
        .map_err(|error| error.to_string())
        .and_then(|node| {
            DaemonPorts::open(&node, base)
                .map(|ports| (node, ports))
                .map_err(|error| error.to_string())
        });
    let (_node, ports) = match opened {
        Ok(opened) => {
            let _ = ready.send(Ok(()));
            opened
        }
        Err(error) => {
            let _ = ready.send(Err(error));
            return;
        }
    };
    let mut seq = 0_u64;
    let mut next_publish = Instant::now();
    while !stop.load(Ordering::Relaxed) {
        let offer = ports.offer();
        let echoes = ports.echoes();
        let mut inner = inner.lock().expect("lane daemon lock");
        match offer {
            Ok(Some(message)) => match OfferInfo::from_wire(&message) {
                Ok(offer) => inner.offer = Some((offer, Instant::now())),
                Err(error) => inner.error = Some(format!("offer refused: {error}")),
            },
            Ok(None) => {}
            Err(error) => warn!(%error, "lane offer receive failed"),
        }
        if let Ok(echoes) = echoes {
            for echo in echoes {
                match EchoRecord::from_wire(&echo) {
                    Ok(record) => inner.echoes.push(record),
                    Err(error) => inner.error = Some(format!("echo refused: {error}")),
                }
            }
        }
        let now = Instant::now();
        if !inner.silent && (inner.publish_now || now >= next_publish) {
            inner.publish_now = false;
            next_publish = now + Duration::from_millis(CONTROL_PERIOD_MS);
            seq += 1;
            match control_to_wire(&inner.authority, seq, 100) {
                Ok(message) => {
                    if let Err(error) = ports.control(message) {
                        warn!(%error, "lane control publish failed");
                    }
                }
                Err(error) => inner.error = Some(format!("control does not encode: {error}")),
            }
        }
        drop(inner);
        std::thread::sleep(Duration::from_millis(2));
    }
}
