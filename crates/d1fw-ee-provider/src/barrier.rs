//! The stop barrier: no `joints` or `set` call for a command issued before a
//! stop reaches the provider after that stop, every motion call in flight
//! at a stop is followed by a successful `stop()` before the next motion
//! call, and when no `stop()` succeeds no motion call is made again.
//!
//! A stop event (a raised stop generation or a `stop` request) raises
//! `stop_req`. Motion calls run under a read guard of `gate` and only while
//! the barrier is settled (`stop_done == stop_req`, `stop_done` being the
//! value the gate guards); the stop worker takes the write guard, which
//! waits for every motion call in flight and, the lock being fair, holds
//! back new ones, and settles `stop_done` to the `stop_req` it sampled only
//! when `stop()` returned `Ok`. A runtime starts unsettled (`stop_req = 1`,
//! `stop_done = 0`), so its first motion follows a successful `stop()`.

use std::{
    sync::{
        Arc, Mutex, PoisonError,
        atomic::{AtomicBool, AtomicU64, Ordering},
    },
    time::{Duration, Instant},
};

use tokio::{
    sync::{Notify, RwLock, RwLockReadGuard, watch},
    task::AbortHandle,
};
use tracing::{error, warn};

use crate::Provider;

/// The `tracing` target of the barrier's attempt and fatal lines.
const TARGET: &str = "d1fw_ee_provider::barrier";

/// Failed barrier attempts retried after the first, before the runtime
/// gives up: six attempts in all.
const STOP_RETRIES: u32 = 5;

/// The backoff after the first failed attempt; it doubles after each
/// further one (20, 40, 80, 160, 320 ms).
const FIRST_BACKOFF: Duration = Duration::from_millis(20);

/// How long a motion call may keep the barrier stop waiting before the
/// watchdog fault is published: the time the daemon gives a `stop` to be
/// answered (`end_effector.shm/1` §4 rule 8), after which it already
/// reports the stop as failed.
const OUTLIVED_AFTER: Duration = Duration::from_secs(2);

/// How often the watchdog looks.
const WATCHDOG_PERIOD: Duration = Duration::from_millis(100);

/// The process exit status for a fatal: the runtime gave up because no
/// barrier `stop()` succeeded.
pub const EXIT_STOP_FAILED: u8 = 3;

/// Why the runtime stopped serving on its own.
#[derive(Debug, Clone, PartialEq, Eq)]
#[non_exhaustive]
pub enum Fatal {
    /// The barrier's `stop()` failed this many consecutive times (one
    /// attempt and its retries); `last_error` is the last failure's
    /// message.
    StopFailed {
        /// Consecutive failed barrier attempts.
        attempts: u32,
        /// The last attempt's error message.
        last_error: String,
    },
}

/// What the runtime does on a fatal.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
#[non_exhaustive]
pub enum FatalPolicy {
    /// Log it and end the process with [`EXIT_STOP_FAILED`]. Destructors do
    /// not run.
    #[default]
    Exit,
    /// Only report it: stop serving and resolve
    /// [`crate::ProviderHandle::fatal`]; the application ends the process.
    Report,
}

/// The barrier's state, shared by the port thread, the motion calls, the
/// stop worker and the watchdog.
pub(crate) struct Barrier {
    stop_req: AtomicU64,
    /// The newest `mono_ns` of a message that raised `stop_req`; a command
    /// stamped at or before it was issued before a stop.
    stop_mono_ns: AtomicU64,
    /// Guards `stop_done`.
    gate: RwLock<u64>,
    /// `stop_done`, for a motion call waiting for the worker; also bumped
    /// on termination to wake it.
    progress: watch::Sender<u64>,
    wake: Notify,
    terminated: AtomicBool,
    /// When the worker began waiting for the write guard, while it waits.
    waiting_since: Mutex<Option<Instant>>,
    /// The fault `stop-failed: <error>` while a barrier stop is failing.
    stop_failed: Mutex<Option<String>>,
    /// The watchdog fault while a motion call outlives a stop.
    outlived: Mutex<Option<String>>,
}

fn lock<T>(mutex: &Mutex<T>) -> std::sync::MutexGuard<'_, T> {
    mutex.lock().unwrap_or_else(PoisonError::into_inner)
}

impl Barrier {
    /// An unsettled barrier.
    pub(crate) fn new() -> Self {
        Self {
            stop_req: AtomicU64::new(1),
            stop_mono_ns: AtomicU64::new(0),
            gate: RwLock::new(0),
            progress: watch::channel(0).0,
            wake: Notify::new(),
            terminated: AtomicBool::new(false),
            waiting_since: Mutex::new(None),
            stop_failed: Mutex::new(None),
            outlived: Mutex::new(None),
        }
    }

    /// A stop event, from a message stamped `mono_ns`.
    pub(crate) fn raise(&self, mono_ns: u64) {
        self.stop_mono_ns.fetch_max(mono_ns, Ordering::SeqCst);
        self.stop_req.fetch_add(1, Ordering::SeqCst);
        self.wake.notify_one();
    }

    /// The epoch a command accepted now is tagged with.
    pub(crate) fn epoch(&self) -> u64 {
        self.stop_req.load(Ordering::SeqCst)
    }

    /// Whether a command stamped `mono_ns` was issued at or before the
    /// newest stop.
    pub(crate) fn issued_before_stop(&self, mono_ns: u64) -> bool {
        mono_ns <= self.stop_mono_ns.load(Ordering::SeqCst)
    }

    /// The fault motion is refused with: `stop-failed`, or the watchdog's.
    pub(crate) fn fault(&self) -> Option<String> {
        lock(&self.stop_failed)
            .clone()
            .or_else(|| lock(&self.outlived).clone())
    }

    /// Wait until a motion call tagged `epoch` may run, and return the read
    /// guard to hold until it returns; `None` when a stop came after it was
    /// accepted (or the runtime gave up), so it must not run.
    pub(crate) async fn admit(&self, epoch: u64) -> Option<RwLockReadGuard<'_, u64>> {
        let mut progress = self.progress.subscribe();
        loop {
            progress.borrow_and_update();
            if self.terminated.load(Ordering::SeqCst) {
                return None;
            }
            let guard = self.gate.read().await;
            let stop_req = self.stop_req.load(Ordering::SeqCst);
            if epoch < stop_req || self.terminated.load(Ordering::SeqCst) {
                return None;
            }
            if *guard == stop_req {
                return Some(guard);
            }
            drop(guard);
            if progress.changed().await.is_err() {
                return None;
            }
        }
    }
}

/// What the stop worker ends the runtime with.
pub(crate) struct Termination {
    /// The port thread's stop flag.
    pub(crate) halt: Arc<AtomicBool>,
    /// The read, joint, tick and watchdog tasks.
    pub(crate) tasks: Arc<Mutex<Vec<AbortHandle>>>,
    pub(crate) fatal: Arc<watch::Sender<Option<Fatal>>>,
    pub(crate) policy: FatalPolicy,
}

impl Termination {
    fn terminate(&self, barrier: &Barrier, fatal: Fatal) {
        self.halt.store(true, Ordering::SeqCst);
        barrier.terminated.store(true, Ordering::SeqCst);
        for task in lock(&self.tasks).drain(..) {
            task.abort();
        }
        barrier.progress.send_modify(|_| {});
        let Fatal::StopFailed {
            attempts,
            last_error,
        } = &fatal;
        self.fatal.send_replace(Some(fatal.clone()));
        if self.policy == FatalPolicy::Exit {
            error!(
                target: TARGET,
                attempts,
                last_error = last_error.as_str(),
                "no stop succeeded; the provider stops serving and exits with status {EXIT_STOP_FAILED}"
            );
            std::process::exit(i32::from(EXIT_STOP_FAILED));
        }
    }
}

/// The single stop worker: settle the barrier whenever it lags, retrying a
/// failed `stop()` with backoff, and terminate after
/// `1 + STOP_RETRIES` consecutive failures.
pub(crate) async fn run_worker(
    barrier: Arc<Barrier>,
    provider: Arc<dyn Provider>,
    termination: Termination,
) {
    let attempts_max = 1 + STOP_RETRIES;
    let mut done = 0_u64;
    let mut failures = 0_u32;
    loop {
        while done < barrier.stop_req.load(Ordering::SeqCst) {
            *lock(&barrier.waiting_since) = Some(Instant::now());
            let mut gate = barrier.gate.write().await;
            {
                // Under `waiting_since`, as the watchdog raises the fault.
                let mut waiting = lock(&barrier.waiting_since);
                *waiting = None;
                *lock(&barrier.outlived) = None;
            }
            let sampled = barrier.stop_req.load(Ordering::SeqCst);
            let last_error = match provider.stop().await {
                Ok(()) => {
                    *gate = sampled;
                    done = sampled;
                    failures = 0;
                    *lock(&barrier.stop_failed) = None;
                    None
                }
                Err(failure) => {
                    failures += 1;
                    warn!(
                        target: TARGET,
                        "stop barrier attempt {failures}/{attempts_max} failed: {}",
                        failure.message
                    );
                    *lock(&barrier.stop_failed) = Some(format!("stop-failed: {}", failure.message));
                    Some(failure.message)
                }
            };
            drop(gate);
            barrier.progress.send_replace(done);
            if let Some(last_error) = last_error {
                if failures > STOP_RETRIES {
                    termination.terminate(
                        &barrier,
                        Fatal::StopFailed {
                            attempts: failures,
                            last_error,
                        },
                    );
                    return;
                }
                tokio::time::sleep(FIRST_BACKOFF * (1 << (failures - 1))).await;
            }
        }
        barrier.wake.notified().await;
    }
}

/// Publish the watchdog fault while the worker has waited longer than
/// [`OUTLIVED_AFTER`] for a motion call to return.
pub(crate) async fn run_watchdog(barrier: Arc<Barrier>) {
    let mut interval = tokio::time::interval(WATCHDOG_PERIOD);
    loop {
        interval.tick().await;
        let waiting = lock(&barrier.waiting_since);
        if let Some(since) = *waiting {
            let waited = since.elapsed();
            if waited > OUTLIVED_AFTER {
                *lock(&barrier.outlived) = Some(format!(
                    "provider call outlived a stop by {} s",
                    waited.as_secs()
                ));
            }
        }
        drop(waiting);
    }
}
