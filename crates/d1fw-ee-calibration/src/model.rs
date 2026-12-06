//! The decoded report, request and response, the procedure declaration and
//! the run report, and their strict codecs.

use std::collections::BTreeMap;

use serde::{Deserialize, Serialize};
use serde_json::Value;

use crate::{
    MAX_DURATION_MS, MAX_LABEL_BYTES, MAX_PROCEDURE_ID_BYTES, MAX_PROCEDURES,
    MAX_RUN_MESSAGE_BYTES, MAX_STEP_BYTES, MAX_STEPS, MIN_DURATION_MS, Op, PROCEDURES_LEN, RUN_LEN,
    RunState, SCHEMA_VERSION, Status, monotonic_ns,
    wire::{self, Zeroed},
};

/// Why a message does not encode or decode, or a port failed.
#[derive(Debug, Clone, PartialEq, Eq, thiserror::Error)]
pub enum CalibrationError {
    /// A message or a value breaks a rule of the contract.
    #[error("invalid: {0}")]
    Invalid(String),
    /// iceoryx2 refused a service or a port.
    #[error("transport: {0}")]
    Transport(String),
}

fn invalid<T>(message: impl Into<String>) -> Result<T, CalibrationError> {
    Err(CalibrationError::Invalid(message.into()))
}

fn put_text(field: &mut [u8], text: &str, what: &str) -> Result<(), CalibrationError> {
    if text.len() > field.len() {
        return invalid(format!(
            "{what} is {} bytes, more than {}",
            text.len(),
            field.len()
        ));
    }
    if text.contains('\0') {
        return invalid(format!("{what} contains a NUL"));
    }
    field[..text.len()].copy_from_slice(text.as_bytes());
    Ok(())
}

/// `text` cut to at most `max` bytes on a character boundary.
fn clip(text: &str, max: usize) -> &str {
    if text.len() <= max {
        return text;
    }
    let mut end = max;
    while !text.is_char_boundary(end) {
        end -= 1;
    }
    &text[..end]
}

fn get_text(field: &[u8], what: &str) -> Result<String, CalibrationError> {
    let end = field
        .iter()
        .position(|byte| *byte == 0)
        .unwrap_or(field.len());
    if field[end..].iter().any(|byte| *byte != 0) {
        return invalid(format!("{what} has bytes after its NUL padding"));
    }
    std::str::from_utf8(&field[..end])
        .map(str::to_owned)
        .map_err(|_| CalibrationError::Invalid(format!("{what} is not UTF-8")))
}

fn get_json(field: &[u8], len: u32, what: &str) -> Result<Option<Value>, CalibrationError> {
    let len = usize::try_from(len).unwrap_or(usize::MAX);
    if len > field.len() {
        return invalid(format!(
            "{what}_len {len} exceeds its capacity {}",
            field.len()
        ));
    }
    if field[len..].iter().any(|byte| *byte != 0) {
        return invalid(format!("{what} has bytes past its length"));
    }
    if len == 0 {
        return Ok(None);
    }
    serde_json::from_slice(&field[..len])
        .map(Some)
        .map_err(|error| CalibrationError::Invalid(format!("{what} is not JSON: {error}")))
}

fn put_json(field: &mut [u8], value: &impl Serialize, what: &str) -> Result<u32, CalibrationError> {
    let bytes = serde_json::to_vec(value).map_err(|error| {
        CalibrationError::Invalid(format!("{what} does not serialize: {error}"))
    })?;
    if bytes.len() > field.len() {
        return invalid(format!(
            "{what} is {} bytes of JSON, more than {}",
            bytes.len(),
            field.len()
        ));
    }
    field[..bytes.len()].copy_from_slice(&bytes);
    Ok(u32::try_from(bytes.len()).unwrap_or(u32::MAX))
}

/// A text a person reads, by language: `en` is required, every other
/// language optional (`ja` for the D1's operators). Keys are BCP 47 tags of
/// 2 to 16 bytes of ASCII letters, digits and `-`.
pub type Text = BTreeMap<String, String>;

fn check_text(text: &Text, max: usize, what: &str) -> Result<(), CalibrationError> {
    if !text.get("en").is_some_and(|en| !en.trim().is_empty()) {
        return invalid(format!("{what} has no `en` text"));
    }
    for (language, value) in text {
        if !(2..=16).contains(&language.len())
            || !language
                .bytes()
                .all(|byte| byte.is_ascii_alphanumeric() || byte == b'-')
        {
            return invalid(format!("{what} names a language {language:?}"));
        }
        if value.trim().is_empty() || value.len() > max || value.contains('\0') {
            return invalid(format!(
                "{what} in {language} must be 1 to {max} bytes without NUL"
            ));
        }
    }
    Ok(())
}

/// One calibration procedure a provider declares.
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Procedure {
    /// The id a client names it by: 1 to 32 bytes of `a-z`, `0-9` and `_`,
    /// unique among the provider's procedures.
    pub id: String,
    /// What it is called, by language.
    pub label: Text,
    /// What the operator does, in order, by language: 1 to 8 steps.
    pub steps: Vec<Text>,
    /// Whether the provider moves the end effector during the run. A run
    /// that moves is a motion: it is aborted by every stop and soft kill
    /// like any other.
    pub moves: bool,
    /// Whether the end effector must be free (holding nothing, touching
    /// nothing) before the run starts.
    pub needs_free: bool,
    /// The longest the run may take, milliseconds (100 to 600000): a run
    /// still going then is ended `failed`.
    pub max_duration_ms: u32,
}

impl Procedure {
    /// Why this procedure is not one the contract allows.
    ///
    /// # Errors
    ///
    /// [`CalibrationError::Invalid`] naming the first defect.
    pub fn check(&self) -> Result<(), CalibrationError> {
        if self.id.is_empty()
            || self.id.len() > MAX_PROCEDURE_ID_BYTES
            || !self
                .id
                .bytes()
                .all(|byte| byte.is_ascii_lowercase() || byte.is_ascii_digit() || byte == b'_')
        {
            return invalid(format!(
                "procedure id {:?} must be 1 to {MAX_PROCEDURE_ID_BYTES} bytes of a-z, 0-9 and _",
                self.id
            ));
        }
        check_text(
            &self.label,
            MAX_LABEL_BYTES,
            &format!("the label of {}", self.id),
        )?;
        if self.steps.is_empty() || self.steps.len() > MAX_STEPS {
            return invalid(format!(
                "procedure {} lists {} steps; 1 to {MAX_STEPS} are allowed",
                self.id,
                self.steps.len()
            ));
        }
        for (index, step) in self.steps.iter().enumerate() {
            check_text(
                step,
                MAX_STEP_BYTES,
                &format!("step {index} of {}", self.id),
            )?;
        }
        if !(MIN_DURATION_MS..=MAX_DURATION_MS).contains(&self.max_duration_ms) {
            return invalid(format!(
                "procedure {} declares max_duration_ms {}; {MIN_DURATION_MS} to {MAX_DURATION_MS} \
                 are allowed",
                self.id, self.max_duration_ms
            ));
        }
        Ok(())
    }
}

/// Why a provider's declaration is not one the contract allows: 1 to 16
/// procedures, each valid, ids unique, and their JSON within the report's
/// capacity.
///
/// # Errors
///
/// [`CalibrationError::Invalid`] naming the first defect.
pub fn check_procedures(procedures: &[Procedure]) -> Result<(), CalibrationError> {
    if procedures.is_empty() || procedures.len() > MAX_PROCEDURES {
        return invalid(format!(
            "{} procedures declared; 1 to {MAX_PROCEDURES} are allowed",
            procedures.len()
        ));
    }
    for (index, procedure) in procedures.iter().enumerate() {
        procedure.check()?;
        if procedures[..index]
            .iter()
            .any(|other| other.id == procedure.id)
        {
            return invalid(format!("procedure id {:?} is declared twice", procedure.id));
        }
    }
    let bytes = serde_json::to_vec(procedures)
        .map_err(|error| CalibrationError::Invalid(error.to_string()))?
        .len();
    if bytes > PROCEDURES_LEN {
        return invalid(format!(
            "the procedures are {bytes} bytes of JSON, more than {PROCEDURES_LEN}"
        ));
    }
    Ok(())
}

/// How a run is going, or how it ended: the JSON object of a report's
/// `run`.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct RunReport {
    /// The procedure's id.
    pub procedure: String,
    /// How far along, `0.0` to `1.0`, when the provider knows.
    pub progress: Option<f64>,
    /// The index of the operator step the run is at, when the provider
    /// says.
    pub step: Option<u32>,
    /// What the provider says now, in English, at most 256 bytes.
    pub message: Option<String>,
    /// How long the run has run (or ran), milliseconds.
    pub elapsed_ms: u64,
    /// What the run produced, a JSON object, once it succeeded: a summary
    /// for a person, never the calibration data itself, which stays with
    /// the provider.
    pub result: Option<Value>,
    /// Why it failed or was aborted.
    pub error: Option<String>,
}

/// The newest run, as a report carries it.
#[derive(Debug, Clone, PartialEq)]
pub struct Run {
    /// The run's id, as the daemon drew it.
    pub run_id: u64,
    /// Where it stands; never [`RunState::Idle`].
    pub state: RunState,
    /// How it goes or went.
    pub report: RunReport,
}

impl Run {
    fn check(&self, procedures: &[Procedure]) -> Result<(), CalibrationError> {
        if self.run_id == 0 {
            return invalid("a run's id is zero");
        }
        let report = &self.report;
        let Some(procedure) = procedures.iter().find(|p| p.id == report.procedure) else {
            return invalid(format!(
                "the run names procedure {:?}, which is not declared",
                report.procedure
            ));
        };
        if let Some(progress) = report.progress
            && !(progress.is_finite() && (0.0..=1.0).contains(&progress))
        {
            return invalid(format!("the run's progress {progress} is outside [0, 1]"));
        }
        if let Some(step) = report.step
            && usize::try_from(step).map_or(true, |step| step >= procedure.steps.len())
        {
            return invalid(format!(
                "the run's step {step} is past the {} steps of {}",
                procedure.steps.len(),
                procedure.id
            ));
        }
        if report
            .message
            .as_ref()
            .is_some_and(|message| message.len() > MAX_RUN_MESSAGE_BYTES)
        {
            return invalid(format!(
                "the run's message is longer than {MAX_RUN_MESSAGE_BYTES} bytes"
            ));
        }
        if report
            .result
            .as_ref()
            .is_some_and(|result| !result.is_object())
        {
            return invalid("the run's result is not a JSON object");
        }
        match self.state {
            RunState::Idle => invalid("a run is never idle"),
            RunState::Running if report.result.is_some() || report.error.is_some() => {
                invalid("a running run carries no result and no error")
            }
            RunState::Succeeded if report.error.is_some() => {
                invalid("a run that succeeded carries no error")
            }
            RunState::Failed | RunState::Aborted
                if report.error.is_none() || report.result.is_some() =>
            {
                invalid("a run that failed or was aborted carries an error and no result")
            }
            _ => Ok(()),
        }
    }
}

/// A provider's report, decoded.
#[derive(Debug, Clone, PartialEq)]
pub struct ReportInfo {
    /// The provider instance.
    pub instance_id: u64,
    /// The descriptor generation the report stands for.
    pub descriptor_generation: u64,
    /// The procedures declared.
    pub procedures: Vec<Procedure>,
    /// The newest run since the provider started, if any.
    pub run: Option<Run>,
    /// When it was published, `CLOCK_MONOTONIC` nanoseconds (0 before it is
    /// encoded).
    pub mono_ns: u64,
}

impl ReportInfo {
    /// The report as published, stamped now. A run report whose JSON does
    /// not fit is sent with its `result` replaced by
    /// `{"dropped": "the result did not fit the report"}`.
    ///
    /// # Errors
    ///
    /// [`CalibrationError::Invalid`] for a report the contract refuses.
    pub fn to_wire(&self, seq: u64) -> Result<wire::Report, CalibrationError> {
        if self.instance_id == 0 {
            return invalid("the report's instance_id is zero");
        }
        check_procedures(&self.procedures)?;
        let mut message = wire::Report::zeroed();
        message.schema_version = SCHEMA_VERSION;
        message.instance_id = self.instance_id;
        message.seq = seq;
        message.mono_ns = monotonic_ns();
        message.descriptor_generation = self.descriptor_generation;
        message.procedures_len = put_json(&mut message.procedures, &self.procedures, "procedures")?;
        match &self.run {
            None => message.state = RunState::Idle.code(),
            Some(run) => {
                let mut run = run.clone();
                if let Some(text) = &mut run.report.message {
                    *text = clip(text, MAX_RUN_MESSAGE_BYTES).to_owned();
                }
                run.check(&self.procedures)?;
                message.state = run.state.code();
                message.run_id = run.run_id;
                message.run_len = match put_json(&mut message.run, &run.report, "run") {
                    Ok(len) => len,
                    Err(_) if run.report.result.is_some() => {
                        message.run = [0; RUN_LEN];
                        run.report.result = Some(serde_json::json!({
                            "dropped": "the result did not fit the report"
                        }));
                        put_json(&mut message.run, &run.report, "run")?
                    }
                    Err(error) => return Err(error),
                };
            }
        }
        Ok(message)
    }

    /// Decode a report.
    ///
    /// # Errors
    ///
    /// [`CalibrationError::Invalid`] naming the first defect.
    pub fn from_wire(message: &wire::Report) -> Result<Self, CalibrationError> {
        if message.schema_version != SCHEMA_VERSION {
            return invalid(format!(
                "report schema_version {} is not {SCHEMA_VERSION}",
                message.schema_version
            ));
        }
        if message.instance_id == 0 {
            return invalid("the report's instance_id is zero");
        }
        let Some(state) = RunState::from_code(message.state) else {
            return invalid(format!("report state {} is not a state", message.state));
        };
        let procedures: Vec<Procedure> =
            match get_json(&message.procedures, message.procedures_len, "procedures")? {
                Some(value) => serde_json::from_value(value).map_err(|error| {
                    CalibrationError::Invalid(format!("the procedures: {error}"))
                })?,
                None => Vec::new(),
            };
        check_procedures(&procedures)?;
        let run_json = get_json(&message.run, message.run_len, "run")?;
        let run = match (state, run_json) {
            (RunState::Idle, None) if message.run_id == 0 => None,
            (RunState::Idle, _) => return invalid("an idle report carries a run"),
            (_, None) => return invalid("a report with a run state carries no run"),
            (state, Some(value)) => {
                let report: RunReport = serde_json::from_value(value)
                    .map_err(|error| CalibrationError::Invalid(format!("the run: {error}")))?;
                let run = Run {
                    run_id: message.run_id,
                    state,
                    report,
                };
                run.check(&procedures)?;
                Some(run)
            }
        };
        Ok(Self {
            instance_id: message.instance_id,
            descriptor_generation: message.descriptor_generation,
            procedures,
            run,
            mono_ns: message.mono_ns,
        })
    }
}

/// What a request asks, decoded.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum RequestKind {
    /// Start `procedure` as the run `run_id`.
    Start {
        /// The procedure's id.
        procedure: String,
        /// The new run's id, non-zero.
        run_id: u64,
        /// The provider instance the request is for.
        target_instance_id: u64,
        /// The descriptor generation it was made against.
        descriptor_generation: u64,
        /// Not started after this `CLOCK_MONOTONIC` time.
        start_by_mono_ns: u64,
    },
    /// Abort the run `run_id`, or whatever runs for zero.
    Abort {
        /// The run to abort, or zero.
        run_id: u64,
    },
}

/// A daemon's request, decoded.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct RequestInfo {
    /// The daemon instance.
    pub instance_id: u64,
    /// What it asks.
    pub kind: RequestKind,
}

impl RequestInfo {
    /// The request as sent, stamped now with the daemon's `instance_id` and
    /// `seq`.
    ///
    /// # Errors
    ///
    /// [`CalibrationError::Invalid`] for a request the contract refuses.
    pub fn to_wire(&self, seq: u64) -> Result<wire::Request, CalibrationError> {
        if self.instance_id == 0 {
            return invalid("the request's instance_id is zero");
        }
        let mut message = wire::Request::zeroed();
        message.schema_version = SCHEMA_VERSION;
        message.instance_id = self.instance_id;
        message.seq = seq;
        message.mono_ns = monotonic_ns();
        match &self.kind {
            RequestKind::Start {
                procedure,
                run_id,
                target_instance_id,
                descriptor_generation,
                start_by_mono_ns,
            } => {
                if *run_id == 0 {
                    return invalid("a start's run_id is zero");
                }
                if procedure.is_empty() {
                    return invalid("a start names no procedure");
                }
                message.op = Op::Start.code();
                message.run_id = *run_id;
                message.target_instance_id = *target_instance_id;
                message.descriptor_generation = *descriptor_generation;
                message.start_by_mono_ns = *start_by_mono_ns;
                put_text(&mut message.procedure, procedure, "procedure")?;
            }
            RequestKind::Abort { run_id } => {
                message.op = Op::Abort.code();
                message.run_id = *run_id;
            }
        }
        Ok(message)
    }

    /// Decode a request.
    ///
    /// # Errors
    ///
    /// [`CalibrationError::Invalid`] naming the first defect.
    pub fn from_wire(message: &wire::Request) -> Result<Self, CalibrationError> {
        if message.schema_version != SCHEMA_VERSION {
            return invalid(format!(
                "request schema_version {} is not {SCHEMA_VERSION}",
                message.schema_version
            ));
        }
        let procedure = get_text(&message.procedure, "procedure")?;
        let kind = match Op::from_code(message.op) {
            Some(Op::Start) => {
                if message.run_id == 0 {
                    return invalid("a start's run_id is zero");
                }
                if procedure.is_empty() {
                    return invalid("a start names no procedure");
                }
                RequestKind::Start {
                    procedure,
                    run_id: message.run_id,
                    target_instance_id: message.target_instance_id,
                    descriptor_generation: message.descriptor_generation,
                    start_by_mono_ns: message.start_by_mono_ns,
                }
            }
            Some(Op::Abort) => RequestKind::Abort {
                run_id: message.run_id,
            },
            None => return invalid(format!("request op {} is not an op", message.op)),
        };
        Ok(Self {
            instance_id: message.instance_id,
            kind,
        })
    }
}

/// A provider's answer, decoded.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct ResponseInfo {
    /// How the request went.
    pub status: Status,
    /// The run the answer concerns, or zero.
    pub run_id: u64,
    /// Why, unless `ok`.
    pub message: String,
}

impl ResponseInfo {
    /// The answer as sent. A message longer than the field is cut on a
    /// character boundary.
    #[must_use]
    pub fn to_wire(&self, instance_id: u64, seq: u64) -> wire::Response {
        let mut message = wire::Response::zeroed();
        message.schema_version = SCHEMA_VERSION;
        message.status = self.status.code();
        message.instance_id = instance_id;
        message.seq = seq;
        message.mono_ns = monotonic_ns();
        message.run_id = self.run_id;
        let text = clip(&self.message, message.message.len()).replace('\0', " ");
        message.message[..text.len()].copy_from_slice(text.as_bytes());
        message
    }

    /// Decode an answer.
    ///
    /// # Errors
    ///
    /// [`CalibrationError::Invalid`] naming the first defect.
    pub fn from_wire(message: &wire::Response) -> Result<Self, CalibrationError> {
        if message.schema_version != SCHEMA_VERSION {
            return invalid(format!(
                "response schema_version {} is not {SCHEMA_VERSION}",
                message.schema_version
            ));
        }
        let Some(status) = Status::from_code(message.status) else {
            return invalid(format!(
                "response status {} is not a status",
                message.status
            ));
        };
        Ok(Self {
            status,
            run_id: message.run_id,
            message: get_text(&message.message, "message")?,
        })
    }
}

#[cfg(test)]
mod tests {
    use serde_json::json;

    use super::*;

    fn text(en: &str, ja: &str) -> Text {
        [
            ("en".to_owned(), en.to_owned()),
            ("ja".to_owned(), ja.to_owned()),
        ]
        .into_iter()
        .collect()
    }

    fn zero() -> Procedure {
        Procedure {
            id: "zero".to_owned(),
            label: text("Zero", "ゼロ点"),
            steps: vec![text("Hold it still.", "静止させてください。")],
            moves: false,
            needs_free: true,
            max_duration_ms: 5000,
        }
    }

    fn report(run: Option<Run>) -> ReportInfo {
        ReportInfo {
            instance_id: 7,
            descriptor_generation: 1,
            procedures: vec![zero()],
            run,
            mono_ns: 0,
        }
    }

    fn running() -> Run {
        Run {
            run_id: 42,
            state: RunState::Running,
            report: RunReport {
                procedure: "zero".to_owned(),
                progress: Some(0.5),
                step: Some(0),
                message: Some("capturing".to_owned()),
                elapsed_ms: 250,
                result: None,
                error: None,
            },
        }
    }

    #[test]
    fn a_report_round_trips_idle_and_with_a_run() {
        for info in [report(None), report(Some(running()))] {
            let decoded = ReportInfo::from_wire(&info.to_wire(3).unwrap()).unwrap();
            assert_eq!(decoded.procedures, info.procedures);
            assert_eq!(decoded.run, info.run);
            assert_eq!(decoded.instance_id, 7);
        }
        let mut done = running();
        done.state = RunState::Succeeded;
        done.report.result = Some(json!({"samples": 50}));
        let decoded =
            ReportInfo::from_wire(&report(Some(done.clone())).to_wire(4).unwrap()).unwrap();
        assert_eq!(decoded.run, Some(done));
    }

    #[test]
    fn a_declaration_breaking_a_rule_is_refused() {
        let mut bad = zero();
        bad.id = "Zero".to_owned();
        assert!(check_procedures(&[bad]).is_err());
        let mut bad = zero();
        bad.label.remove("en");
        assert!(check_procedures(&[bad]).is_err());
        let mut bad = zero();
        bad.steps.clear();
        assert!(check_procedures(&[bad]).is_err());
        let mut bad = zero();
        bad.max_duration_ms = 50;
        assert!(check_procedures(&[bad]).is_err());
        assert!(check_procedures(&[zero(), zero()]).is_err(), "a twin id");
        assert!(check_procedures(&[]).is_err(), "none declared");
        check_procedures(&[zero()]).unwrap();
    }

    #[test]
    fn a_run_breaking_a_rule_is_refused() {
        let mut run = running();
        run.report.procedure = "range".to_owned();
        assert!(
            report(Some(run)).to_wire(1).is_err(),
            "undeclared procedure"
        );
        let mut run = running();
        run.report.step = Some(1);
        assert!(report(Some(run)).to_wire(1).is_err(), "step past the list");
        let mut run = running();
        run.report.progress = Some(1.5);
        assert!(report(Some(run)).to_wire(1).is_err(), "progress past 1");
        let mut run = running();
        run.state = RunState::Aborted;
        assert!(report(Some(run.clone())).to_wire(1).is_err(), "no error");
        run.report.error = Some("stopped".to_owned());
        report(Some(run)).to_wire(1).unwrap();
    }

    #[test]
    fn a_result_too_large_for_the_report_is_replaced() {
        let mut done = running();
        done.state = RunState::Succeeded;
        done.report.result = Some(json!({"big": "x".repeat(RUN_LEN)}));
        let decoded = ReportInfo::from_wire(&report(Some(done)).to_wire(1).unwrap()).unwrap();
        assert_eq!(
            decoded.run.unwrap().report.result,
            Some(json!({"dropped": "the result did not fit the report"}))
        );
    }

    #[test]
    fn a_report_with_bytes_past_its_length_is_refused() {
        let mut message = report(None).to_wire(1).unwrap();
        message.run[0] = b'{';
        assert!(ReportInfo::from_wire(&message).is_err());
        let mut message = report(None).to_wire(1).unwrap();
        message.state = 9;
        assert!(ReportInfo::from_wire(&message).is_err());
    }

    #[test]
    fn requests_and_responses_round_trip() {
        for kind in [
            RequestKind::Start {
                procedure: "zero".to_owned(),
                run_id: 9,
                target_instance_id: 7,
                descriptor_generation: 1,
                start_by_mono_ns: 123,
            },
            RequestKind::Abort { run_id: 0 },
        ] {
            let info = RequestInfo {
                instance_id: 5,
                kind,
            };
            assert_eq!(
                RequestInfo::from_wire(&info.to_wire(1).unwrap()).unwrap(),
                info
            );
        }
        let start = RequestInfo {
            instance_id: 5,
            kind: RequestKind::Start {
                procedure: "zero".to_owned(),
                run_id: 0,
                target_instance_id: 7,
                descriptor_generation: 1,
                start_by_mono_ns: 0,
            },
        };
        assert!(start.to_wire(1).is_err(), "a start without a run id");
        let answer = ResponseInfo {
            status: Status::Refused,
            run_id: 9,
            message: "é".repeat(200),
        };
        let decoded = ResponseInfo::from_wire(&answer.to_wire(7, 1)).unwrap();
        assert_eq!(decoded.status, Status::Refused);
        assert!(decoded.message.len() <= crate::MESSAGE_LEN);
    }
}
