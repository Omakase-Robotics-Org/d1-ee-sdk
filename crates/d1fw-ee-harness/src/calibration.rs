//! The daemon's side of `end_effector_calibration.shm/1`, for a provider's
//! tests.
//!
//! [`CalibrationDaemon`] reads a side's calibration report and sends start
//! and abort requests from a thread of its own, the way d1-firmwared does;
//! [`crate::conformance::calibration`] drives a provider through the rules
//! of the contract with it.

use std::{
    sync::{
        Arc, Mutex,
        atomic::{AtomicBool, Ordering},
        mpsc,
    },
    time::{Duration, Instant},
};

use d1fw_ee_calibration::{
    ANSWER_TIMEOUT_MS, REPORT_STALE_MS, START_DEADLINE_MS, Status,
    model::{ReportInfo, RequestInfo, RequestKind, ResponseInfo, Run},
    monotonic_ns,
    ports::{DaemonPorts, PendingCalibration},
    random_nonzero,
};
use d1fw_ee_shm_contract::root::ShmRoot;
use tracing::warn;

type Reply = mpsc::Sender<Result<ResponseInfo, String>>;

#[derive(Debug, Default)]
struct Inner {
    report: Option<(ReportInfo, Instant)>,
    error: Option<String>,
}

/// One side's calibration, as the daemon reads and drives it.
#[derive(Debug)]
pub struct CalibrationDaemon {
    inner: Arc<Mutex<Inner>>,
    requests: mpsc::Sender<(RequestKind, Reply)>,
    stop: Arc<AtomicBool>,
    thread: Option<std::thread::JoinHandle<()>>,
}

impl CalibrationDaemon {
    /// Read and drive the calibration of the side `base` under `root`.
    ///
    /// # Panics
    ///
    /// When the node or the ports cannot be created.
    #[must_use]
    pub fn start(root: &ShmRoot, base: &str) -> Self {
        let inner = Arc::new(Mutex::new(Inner::default()));
        let stop = Arc::new(AtomicBool::new(false));
        let (requests, receiver) = mpsc::channel();
        let (ready, opened) = mpsc::channel();
        let thread = {
            let inner = Arc::clone(&inner);
            let stop = Arc::clone(&stop);
            let root = root.clone();
            let base = base.to_owned();
            std::thread::Builder::new()
                .name("calibration-daemon".to_owned())
                .spawn(move || run(&root, &base, &inner, &stop, &receiver, &ready))
                .expect("spawn the calibration daemon thread")
        };
        opened
            .recv()
            .expect("the calibration daemon thread answers")
            .expect("open the calibration daemon's ports");
        Self {
            inner,
            requests,
            stop,
            thread: Some(thread),
        }
    }

    fn with<T>(&self, f: impl FnOnce(&mut Inner) -> T) -> T {
        f(&mut self.inner.lock().expect("calibration daemon lock"))
    }

    /// The newest report no older than the contract's stale threshold.
    #[must_use]
    pub fn report(&self) -> Option<ReportInfo> {
        self.with(|inner| {
            inner
                .report
                .as_ref()
                .filter(|(_, seen)| seen.elapsed() <= Duration::from_millis(REPORT_STALE_MS))
                .map(|(report, _)| report.clone())
        })
    }

    /// Wait up to `wait` for a report.
    ///
    /// # Panics
    ///
    /// When none arrives.
    pub async fn until_reported(&self, wait: Duration) -> ReportInfo {
        let deadline = Instant::now() + wait;
        loop {
            if let Some(report) = self.report() {
                return report;
            }
            assert!(
                Instant::now() < deadline,
                "no calibration report within {wait:?}"
            );
            tokio::time::sleep(Duration::from_millis(5)).await;
        }
    }

    /// Wait up to `wait` for the report's run to be `run_id` and to satisfy
    /// `condition`.
    ///
    /// # Panics
    ///
    /// When it does not.
    pub async fn until_run(
        &self,
        run_id: u64,
        what: &str,
        wait: Duration,
        condition: impl Fn(&Run) -> bool,
    ) -> Run {
        let deadline = Instant::now() + wait;
        loop {
            if let Some(run) = self
                .report()
                .and_then(|report| report.run)
                .filter(|run| run.run_id == run_id && condition(run))
            {
                return run;
            }
            assert!(
                Instant::now() < deadline,
                "calibration run {run_id:016x}: {what} not seen within {wait:?}; the report reads \
                 {:?}",
                self.report().and_then(|report| report.run)
            );
            tokio::time::sleep(Duration::from_millis(5)).await;
        }
    }

    /// Send `kind` and wait for its answer.
    ///
    /// # Errors
    ///
    /// When no provider serves the requests, or none answered within the
    /// contract's timeout.
    pub async fn request(&self, kind: RequestKind) -> Result<ResponseInfo, String> {
        let (reply, answer) = mpsc::channel();
        self.requests
            .send((kind, reply))
            .map_err(|_| "the calibration daemon thread has stopped".to_owned())?;
        let deadline = Instant::now() + Duration::from_millis(ANSWER_TIMEOUT_MS + 500);
        loop {
            match answer.try_recv() {
                Ok(outcome) => return outcome,
                Err(mpsc::TryRecvError::Disconnected) => {
                    return Err("the calibration daemon thread has stopped".to_owned());
                }
                Err(mpsc::TryRecvError::Empty) if Instant::now() > deadline => {
                    return Err("no answer".to_owned());
                }
                Err(mpsc::TryRecvError::Empty) => {
                    tokio::time::sleep(Duration::from_millis(2)).await;
                }
            }
        }
    }

    /// Start `procedure` against the newest report's provider instance and
    /// generation, under a fresh run id: the run id and the answer.
    ///
    /// # Panics
    ///
    /// Without a report.
    pub async fn start_run(&self, procedure: &str) -> (u64, Result<ResponseInfo, String>) {
        let report = self
            .report()
            .expect("a calibration report to start against");
        let run_id = random_nonzero();
        let answer = self
            .request(RequestKind::Start {
                procedure: procedure.to_owned(),
                run_id,
                target_instance_id: report.instance_id,
                descriptor_generation: report.descriptor_generation,
                start_by_mono_ns: monotonic_ns() + START_DEADLINE_MS * 1_000_000,
            })
            .await;
        (run_id, answer)
    }

    /// Abort whatever runs.
    ///
    /// # Errors
    ///
    /// As [`Self::request`].
    pub async fn abort(&self) -> Result<ResponseInfo, String> {
        self.request(RequestKind::Abort { run_id: 0 }).await
    }

    /// The first error the thread met, if any.
    #[must_use]
    pub fn error(&self) -> Option<String> {
        self.with(|inner| inner.error.clone())
    }
}

impl Drop for CalibrationDaemon {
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
    requests: &mpsc::Receiver<(RequestKind, Reply)>,
    ready: &mpsc::Sender<Result<(), String>>,
) {
    let opened = root
        .node("calibration-daemon")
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
    let instance_id = random_nonzero();
    let mut seq = 0_u64;
    let mut waiting: Vec<(PendingCalibration, Instant, Reply)> = Vec::new();
    let read = |inner: &Mutex<Inner>| match ports.report() {
        Ok(Some(message)) => {
            let mut inner = inner.lock().expect("calibration daemon lock");
            match ReportInfo::from_wire(&message) {
                Ok(report) => inner.report = Some((report, Instant::now())),
                Err(error) => inner.error = Some(format!("report refused: {error}")),
            }
        }
        Ok(None) => {}
        Err(error) => warn!(%error, "calibration report receive failed"),
    };
    while !stop.load(Ordering::Relaxed) {
        read(inner);
        while let Ok((kind, reply)) = requests.try_recv() {
            seq += 1;
            let message = match (RequestInfo { instance_id, kind }).to_wire(seq) {
                Ok(message) => message,
                Err(error) => {
                    let _ = reply.send(Err(error.to_string()));
                    continue;
                }
            };
            match ports.send(message) {
                Ok(Some(pending)) => waiting.push((
                    pending,
                    Instant::now() + Duration::from_millis(ANSWER_TIMEOUT_MS),
                    reply,
                )),
                Ok(None) => {
                    let _ = reply.send(Err("no provider serves the requests".to_owned()));
                }
                Err(error) => {
                    let _ = reply.send(Err(error.to_string()));
                }
            }
        }
        let mut answered = Vec::new();
        waiting.retain(|(pending, deadline, reply)| {
            let outcome = match pending.receive() {
                Ok(Some(response)) => {
                    ResponseInfo::from_wire(response.payload()).map_err(|error| error.to_string())
                }
                Ok(None) if Instant::now() > *deadline => Err("no answer in time".to_owned()),
                Ok(None) => return true,
                Err(error) => Err(format!("{error:?}")),
            };
            answered.push((reply.clone(), outcome));
            false
        });
        if !answered.is_empty() {
            // The provider publishes the report a request changed before it
            // answers: read it before handing the answer on.
            read(inner);
            for (reply, outcome) in answered {
                let _ = reply.send(outcome);
            }
        }
        std::thread::sleep(Duration::from_millis(2));
    }
}

/// Whether an answer is `status`.
#[must_use]
pub fn is(answer: &Result<ResponseInfo, String>, status: Status) -> bool {
    answer
        .as_ref()
        .is_ok_and(|response| response.status == status)
}
