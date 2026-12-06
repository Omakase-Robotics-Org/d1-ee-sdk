//! The provider's side of `end_effector_calibration.shm/1`: the declared
//! procedures and the run, kept on the port thread beside
//! `end_effector.shm/1`'s ports.
//!
//! [`CalibrationRuntime`] publishes the report, answers the daemon's start
//! and abort requests, runs a started procedure as a task on the provider's
//! runtime ([`crate::Provider::calibrate`]), ends it on its bound, and is
//! told by the runtime of every stop and of the daemon going away, each of
//! which ends a running run `aborted` (the task's future is dropped).

use std::{
    sync::{
        Arc, Mutex,
        atomic::{AtomicBool, Ordering},
        mpsc,
    },
    time::{Duration, Instant},
};

use d1fw_ee_calibration::{
    CONTROL_ABSENT_MS, MAX_RUN_MESSAGE_BYTES, REPORT_PERIOD_MS, RunState, Status,
    model::{Procedure, ReportInfo, RequestInfo, RequestKind, ResponseInfo, Run, RunReport},
    ports::{ActiveCalibrationRequest, Ipc, ProviderPorts},
};
use d1fw_ee_shm_contract::model::{ContractError, ErrorKind, ProviderError};
use iceoryx2::prelude::Node;
use serde_json::Value;
use tokio::{runtime::Handle, task::AbortHandle};
use tracing::{info, warn};

use crate::Provider;

/// How a running procedure reports its progress, for the daemon to show
/// the operator. Every call publishes the newest values on the next report
/// (the port thread looks every few milliseconds). Cheap to clone.
#[derive(Debug, Clone, Default)]
pub struct CalibrationProgress {
    inner: Arc<Mutex<Progress>>,
    changed: Arc<AtomicBool>,
}

#[derive(Debug, Clone, Default, PartialEq)]
struct Progress {
    progress: Option<f64>,
    step: Option<u32>,
    message: Option<String>,
}

impl CalibrationProgress {
    fn with<T>(&self, change: impl FnOnce(&mut Progress) -> T) -> T {
        let value = change(&mut self.inner.lock().unwrap_or_else(|e| e.into_inner()));
        self.changed.store(true, Ordering::Release);
        value
    }

    /// How far along, `0.0` to `1.0` (clamped; a value that is not finite
    /// reads as unknown).
    pub fn progress(&self, fraction: f64) {
        self.with(|p| p.progress = fraction.is_finite().then(|| fraction.clamp(0.0, 1.0)));
    }

    /// The index of the declared operator step the run is at.
    pub fn step(&self, index: u32) {
        self.with(|p| p.step = Some(index));
    }

    /// What the provider says now, English (cut to 256 bytes).
    pub fn message(&self, text: impl Into<String>) {
        let text = text.into();
        self.with(|p| p.message = Some(text));
    }

    fn take(&self) -> (Progress, bool) {
        let changed = self.changed.swap(false, Ordering::AcqRel);
        (
            self.inner.lock().unwrap_or_else(|e| e.into_inner()).clone(),
            changed,
        )
    }
}

/// The newest run on the port thread.
struct Slot {
    run_id: u64,
    procedure: Procedure,
    state: RunState,
    started: Instant,
    ended_after: Option<Duration>,
    progress: CalibrationProgress,
    task: Option<AbortHandle>,
    result: Option<Value>,
    error: Option<String>,
}

impl Slot {
    fn running(&self) -> bool {
        self.state == RunState::Running
    }

    fn end(&mut self, state: RunState, result: Option<Value>, error: Option<String>) {
        if let Some(task) = self.task.take() {
            task.abort();
        }
        self.state = state;
        self.ended_after = Some(self.started.elapsed());
        self.result = result;
        self.error = error;
    }

    fn to_run(&self) -> Run {
        let (progress, _) = self.progress.take();
        let step = progress.step.filter(|step| {
            usize::try_from(*step).is_ok_and(|step| step < self.procedure.steps.len())
        });
        let message = progress.message.map(|mut message| {
            if message.len() > MAX_RUN_MESSAGE_BYTES {
                let mut end = MAX_RUN_MESSAGE_BYTES;
                while !message.is_char_boundary(end) {
                    end -= 1;
                }
                message.truncate(end);
            }
            message
        });
        let elapsed = self.ended_after.unwrap_or_else(|| self.started.elapsed());
        Run {
            run_id: self.run_id,
            state: self.state,
            report: RunReport {
                procedure: self.procedure.id.clone(),
                progress: if self.state == RunState::Succeeded {
                    Some(1.0)
                } else {
                    progress.progress
                },
                step,
                message,
                elapsed_ms: u64::try_from(elapsed.as_millis()).unwrap_or(u64::MAX),
                result: if self.state == RunState::Succeeded {
                    Some(self.result.clone().unwrap_or_else(|| serde_json::json!({})))
                } else {
                    None
                },
                error: if matches!(self.state, RunState::Failed | RunState::Aborted) {
                    Some(
                        self.error
                            .clone()
                            .unwrap_or_else(|| "the run ended".to_owned()),
                    )
                } else {
                    None
                },
            },
        }
    }
}

/// A run's end, handed back from its task.
#[derive(Debug)]
pub(crate) struct Finished {
    pub(crate) run_id: u64,
    pub(crate) outcome: Result<Value, ProviderError>,
}

/// What a start needs to know of the rest of the provider.
pub(crate) struct Gate<'a> {
    pub(crate) generation: u64,
    pub(crate) daemon_present: bool,
    pub(crate) lane_holder: Option<String>,
    pub(crate) provider: &'a Arc<dyn Provider>,
    pub(crate) runtime: &'a Handle,
    pub(crate) finished: &'a mpsc::Sender<Finished>,
}

/// What the runtime must do after a calibration step.
#[derive(Debug, Default, PartialEq, Eq)]
pub(crate) struct Outcome {
    /// A run whose procedure moves the device ended without a stop
    /// executing: stop the device.
    pub(crate) stop: bool,
}

/// The calibration on the port thread.
pub(crate) struct CalibrationRuntime {
    procedures: Vec<Procedure>,
    instance_id: u64,
    ports: Option<ProviderPorts>,
    report_seq: u64,
    response_seq: u64,
    next_report: Instant,
    publish_now: bool,
    slot: Option<Slot>,
}

impl CalibrationRuntime {
    /// The runtime for `procedures` (already checked), or `None` when the
    /// provider declares none.
    pub(crate) fn new(procedures: Vec<Procedure>, instance_id: u64) -> Option<Self> {
        if procedures.is_empty() {
            return None;
        }
        info!(
            contract = d1fw_ee_calibration::CONTRACT,
            procedures = ?procedures.iter().map(|p| p.id.as_str()).collect::<Vec<_>>(),
            "end-effector provider declares calibration procedures"
        );
        Some(Self {
            procedures,
            instance_id,
            ports: None,
            report_seq: 0,
            response_seq: 0,
            next_report: Instant::now(),
            publish_now: true,
            slot: None,
        })
    }

    /// Open the calibration's ports on `node` (again after a reopen).
    pub(crate) fn open_ports(&mut self, node: &Node<Ipc>, base: &str) -> Result<(), ContractError> {
        self.ports = Some(
            ProviderPorts::open(node, base)
                .map_err(|error| ContractError::Transport(error.to_string()))?,
        );
        self.publish_now = true;
        Ok(())
    }

    /// Give the ports up, as the rest of the services are given up.
    pub(crate) fn close_ports(&mut self) {
        self.ports = None;
    }

    /// Whether a run stands: the procedure has the device.
    pub(crate) fn running(&self) -> bool {
        self.slot.as_ref().is_some_and(Slot::running)
    }

    /// End a running run `aborted` for `why` (a stop, the daemon gone).
    /// Returns whether one was running.
    pub(crate) fn abort(&mut self, why: &str) -> bool {
        let Some(slot) = self.slot.as_mut().filter(|slot| slot.running()) else {
            return false;
        };
        info!(
            run_id = slot.run_id,
            procedure = slot.procedure.id.as_str(),
            why,
            "calibration run aborted"
        );
        slot.end(RunState::Aborted, None, Some(why.to_owned()));
        self.publish_now = true;
        true
    }

    /// A run's task ended.
    pub(crate) fn finish(&mut self, finished: Finished) {
        let Some(slot) = self
            .slot
            .as_mut()
            .filter(|slot| slot.run_id == finished.run_id && slot.running())
        else {
            return;
        };
        slot.task = None;
        match finished.outcome {
            Ok(result) => {
                let result = if result.is_object() {
                    result
                } else {
                    serde_json::json!({ "value": result })
                };
                info!(
                    run_id = slot.run_id,
                    procedure = slot.procedure.id.as_str(),
                    "calibration run succeeded"
                );
                slot.end(RunState::Succeeded, Some(result), None);
            }
            Err(error) => {
                info!(
                    run_id = slot.run_id,
                    procedure = slot.procedure.id.as_str(),
                    error = error.message.as_str(),
                    "calibration run failed"
                );
                slot.end(RunState::Failed, None, Some(error.message));
            }
        }
        self.publish_now = true;
    }

    /// One wake-up of the port thread: the bound, the daemon's presence,
    /// the requests, the report.
    pub(crate) fn step(&mut self, gate: &Gate<'_>) -> Outcome {
        let mut outcome = Outcome::default();
        if !gate.daemon_present
            && let Some(moves) = self.moving()
            && self.abort(&format!(
                "d1-firmwared published no control for {CONTROL_ABSENT_MS} ms"
            ))
        {
            outcome.stop |= moves;
        }
        if let Some(slot) = self.slot.as_mut().filter(|slot| slot.running()) {
            let bound = Duration::from_millis(u64::from(slot.procedure.max_duration_ms));
            if slot.started.elapsed() > bound {
                let moves = slot.procedure.moves;
                warn!(
                    run_id = slot.run_id,
                    procedure = slot.procedure.id.as_str(),
                    "calibration run ran past its declared bound; ending it"
                );
                slot.end(
                    RunState::Failed,
                    None,
                    Some(format!(
                        "the run did not finish within its bound of {} ms",
                        bound.as_millis()
                    )),
                );
                self.publish_now = true;
                outcome.stop |= moves;
            }
        }
        loop {
            let request = match self.ports.as_ref().map(ProviderPorts::receive) {
                Some(Ok(Some(request))) => request,
                Some(Ok(None)) | None => break,
                Some(Err(error)) => {
                    warn!(%error, "calibration request receive failed");
                    break;
                }
            };
            outcome.stop |= self.answer(&request, gate);
        }
        self.publish(gate.generation);
        outcome
    }

    /// Whether the running run's procedure moves the device, `None` without
    /// a run.
    fn moving(&self) -> Option<bool> {
        self.slot
            .as_ref()
            .filter(|slot| slot.running())
            .map(|slot| slot.procedure.moves)
    }

    /// Judge and answer one request; whether the device must be stopped.
    fn answer(&mut self, request: &ActiveCalibrationRequest, gate: &Gate<'_>) -> bool {
        let mut stop = false;
        let response = match RequestInfo::from_wire(request.payload()) {
            Err(error) => refusal(Status::Invalid, 0, error.to_string()),
            Ok(RequestInfo {
                kind: RequestKind::Abort { run_id },
                ..
            }) => {
                let target = self
                    .slot
                    .as_ref()
                    .filter(|slot| slot.running() && (run_id == 0 || slot.run_id == run_id))
                    .map(|slot| (slot.run_id, slot.procedure.moves));
                match target {
                    Some((aborted, moves)) => {
                        self.abort("aborted on request");
                        stop = moves;
                        refusal(Status::Ok, aborted, String::new())
                    }
                    None => refusal(Status::Ok, 0, String::new()),
                }
            }
            Ok(RequestInfo {
                kind:
                    RequestKind::Start {
                        procedure,
                        run_id,
                        target_instance_id,
                        descriptor_generation,
                        start_by_mono_ns,
                    },
                ..
            }) => self.start(
                gate,
                &procedure,
                run_id,
                target_instance_id,
                descriptor_generation,
                start_by_mono_ns,
            ),
        };
        // The report the request changed goes out before its answer.
        self.publish(gate.generation);
        self.response_seq += 1;
        if let Err(error) = request.send_copy(response.to_wire(self.instance_id, self.response_seq))
        {
            warn!(?error, "calibration response send failed");
        }
        stop
    }

    fn start(
        &mut self,
        gate: &Gate<'_>,
        procedure: &str,
        run_id: u64,
        target_instance_id: u64,
        descriptor_generation: u64,
        start_by_mono_ns: u64,
    ) -> ResponseInfo {
        if target_instance_id != self.instance_id {
            return refusal(
                Status::StaleTarget,
                0,
                "the request is for another provider instance",
            );
        }
        if descriptor_generation != gate.generation {
            return refusal(
                Status::StaleTarget,
                0,
                "the request was made against another descriptor generation",
            );
        }
        if d1fw_ee_calibration::monotonic_ns() > start_by_mono_ns {
            return refusal(
                Status::StaleTarget,
                0,
                "the request arrived after its start deadline",
            );
        }
        let Some(declared) = self.procedures.iter().find(|p| p.id == procedure).cloned() else {
            return refusal(
                Status::Unprocessable,
                0,
                format!(
                    "no calibration procedure {procedure:?}; this provider declares {}",
                    self.procedures
                        .iter()
                        .map(|p| p.id.as_str())
                        .collect::<Vec<_>>()
                        .join(", ")
                ),
            );
        };
        if !gate.daemon_present {
            return refusal(
                Status::Refused,
                0,
                format!("d1-firmwared published no control for {CONTROL_ABSENT_MS} ms"),
            );
        }
        if let Some(slot) = self.slot.as_ref().filter(|slot| slot.running()) {
            return refusal(
                Status::Refused,
                0,
                format!(
                    "the calibration {} is running; abort it or wait for it to end",
                    slot.procedure.id
                ),
            );
        }
        if let Some(holder) = &gate.lane_holder {
            return refusal(
                Status::Refused,
                0,
                format!("the side's joints lane is granted to {holder}; a calibration waits"),
            );
        }
        if let Err(error) = gate.provider.calibration_ready(&declared.id) {
            return refusal(status_of(error.kind), 0, error.message);
        }
        let progress = CalibrationProgress::default();
        let task = {
            let provider = Arc::clone(gate.provider);
            let finished = gate.finished.clone();
            let progress = progress.clone();
            let id = declared.id.clone();
            gate.runtime.spawn(async move {
                let outcome = provider.calibrate(&id, progress).await;
                let _ = finished.send(Finished { run_id, outcome });
            })
        };
        info!(
            run_id,
            procedure = declared.id.as_str(),
            "calibration run started"
        );
        self.slot = Some(Slot {
            run_id,
            procedure: declared,
            state: RunState::Running,
            started: Instant::now(),
            ended_after: None,
            progress,
            task: Some(task.abort_handle()),
            result: None,
            error: None,
        });
        self.publish_now = true;
        refusal(Status::Ok, run_id, String::new())
    }

    fn publish(&mut self, generation: u64) {
        let progressed = self
            .slot
            .as_ref()
            .is_some_and(|slot| slot.running() && slot.progress.changed.load(Ordering::Acquire));
        let now = Instant::now();
        if !(self.publish_now || progressed || now >= self.next_report) {
            return;
        }
        let Some(ports) = &self.ports else {
            return;
        };
        self.publish_now = false;
        self.next_report = now + Duration::from_millis(REPORT_PERIOD_MS);
        self.report_seq += 1;
        let report = ReportInfo {
            instance_id: self.instance_id,
            descriptor_generation: generation,
            procedures: self.procedures.clone(),
            run: self.slot.as_ref().map(Slot::to_run),
            mono_ns: 0,
        };
        match report.to_wire(self.report_seq) {
            Ok(message) => {
                if let Err(error) = ports.report(message) {
                    warn!(%error, "calibration report publish failed");
                }
            }
            Err(error) => warn!(%error, "calibration report does not encode"),
        }
    }
}

fn refusal(status: Status, run_id: u64, message: impl Into<String>) -> ResponseInfo {
    ResponseInfo {
        status,
        run_id,
        message: message.into(),
    }
}

/// The contract status of a provider's refusal.
const fn status_of(kind: ErrorKind) -> Status {
    match kind {
        ErrorKind::Refused => Status::Refused,
        ErrorKind::Unprocessable => Status::Unprocessable,
        ErrorKind::Unavailable => Status::Unavailable,
        ErrorKind::Device => Status::Device,
        ErrorKind::Timeout => Status::Timeout,
        ErrorKind::StaleTarget => Status::StaleTarget,
        ErrorKind::Invalid => Status::Invalid,
    }
}
