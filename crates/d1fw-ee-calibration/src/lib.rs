//! The `end_effector_calibration.shm/1` contract: the calibration
//! procedures of an end-effector provider, run on `d1-firmwared`'s request.
//!
//! An end effector on a D1 is served by its own process, the **provider**,
//! to `d1-firmwared`, the **daemon** (`end_effector.shm/1`). How a device is
//! calibrated, and what the calibration produces, is the provider's: the
//! data stays with it on the robot. What a client needs is generic: which
//! procedures a side offers, how to start one, how it is going, how it
//! ended, and how to abort it. This contract carries exactly that:
//!
//! - The provider **reports** on `<base>/calibration` ([`wire::Report`]):
//!   the procedures it declares (a JSON array of [`model::Procedure`]) and
//!   the newest run (its id, [`RunState`] and a JSON
//!   [`model::RunReport`]), at least every [`REPORT_PERIOD_MS`] and at once
//!   on every change of a run.
//! - The daemon **asks** on `<base>/calibration_request`
//!   ([`wire::Request`] → [`wire::Response`]): start a procedure under a
//!   run id it draws, or abort the run.
//! - Every stop the provider executes aborts a running run.
//!
//! The normative text is `spec/end_effector_calibration.shm/1.md` at the
//! repository root; the byte layout is pinned by
//! `spec/end_effector_calibration.shm/1.layout.json` ([`layout`]).
//! `end_effector.shm/1` is not changed: this is an additive sibling, and a
//! provider that declares no procedure is served exactly as before.

pub mod layout;
pub mod model;
pub mod names;
pub mod ports;
pub mod wire;

/// The contract's name and major version, as documents and logs cite it.
pub const CONTRACT: &str = "end_effector_calibration.shm/1";

/// The value of `schema_version` in every message.
pub const SCHEMA_VERSION: u32 = 1;

/// The iceoryx2 version the contract's services are pinned to.
pub const ICEORYX2_VERSION: &str = "0.9.3";

/// The byte capacity of the report's `procedures` (a JSON array).
pub const PROCEDURES_LEN: usize = 8192;

/// The byte capacity of the report's `run` (a JSON object).
pub const RUN_LEN: usize = 4096;

/// The byte capacity of a request's `procedure`.
pub const PROCEDURE_LEN: usize = 64;

/// The byte capacity of a response's `message`.
pub const MESSAGE_LEN: usize = 256;

/// The longest procedure id, bytes (`a-z`, `0-9`, `_`).
pub const MAX_PROCEDURE_ID_BYTES: usize = 32;

/// The most procedures a provider declares.
pub const MAX_PROCEDURES: usize = 16;

/// The most operator steps one procedure lists.
pub const MAX_STEPS: usize = 8;

/// The longest label in one language, bytes.
pub const MAX_LABEL_BYTES: usize = 128;

/// The longest operator step in one language, bytes.
pub const MAX_STEP_BYTES: usize = 512;

/// The longest run message, bytes.
pub const MAX_RUN_MESSAGE_BYTES: usize = 256;

/// The shortest bound a procedure may declare on its duration,
/// milliseconds.
pub const MIN_DURATION_MS: u32 = 100;

/// The longest bound a procedure may declare on its duration, milliseconds.
pub const MAX_DURATION_MS: u32 = 600_000;

/// How often a provider republishes its report, milliseconds, besides at
/// once on every change of a run.
pub const REPORT_PERIOD_MS: u64 = 500;

/// How long after a provider's newest report the daemon takes its
/// calibration as not offered, milliseconds.
pub const REPORT_STALE_MS: u64 = 1500;

/// How long after its issue a start request may still be started,
/// milliseconds (`start_by_mono_ns` = issue + this).
pub const START_DEADLINE_MS: u64 = 250;

/// How long the daemon waits for the answer to a request, milliseconds.
pub const ANSWER_TIMEOUT_MS: u64 = 2000;

/// How long without the daemon's `control` (`end_effector.shm/1`) before a
/// provider aborts a running run and starts none, milliseconds.
pub const CONTROL_ABSENT_MS: u64 = 500;

/// Where a run stands.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum RunState {
    /// No run since the provider started (the report carries no run).
    Idle,
    /// The run is going.
    Running,
    /// The run finished and its result is kept by the provider.
    Succeeded,
    /// The run ended without a result (the procedure failed, or it ran past
    /// its declared bound).
    Failed,
    /// The run was aborted: an abort request, a stop, or the daemon gone.
    Aborted,
}

impl RunState {
    /// Every state, in code order.
    pub const ALL: [Self; 5] = [
        Self::Idle,
        Self::Running,
        Self::Succeeded,
        Self::Failed,
        Self::Aborted,
    ];

    /// The state's code in a report.
    #[must_use]
    pub const fn code(self) -> u32 {
        match self {
            Self::Idle => 0,
            Self::Running => 1,
            Self::Succeeded => 2,
            Self::Failed => 3,
            Self::Aborted => 4,
        }
    }

    /// The state a code names, if any.
    #[must_use]
    pub const fn from_code(code: u32) -> Option<Self> {
        match code {
            0 => Some(Self::Idle),
            1 => Some(Self::Running),
            2 => Some(Self::Succeeded),
            3 => Some(Self::Failed),
            4 => Some(Self::Aborted),
            _ => None,
        }
    }

    /// The state's word, as the daemon's API spells it.
    #[must_use]
    pub const fn as_str(self) -> &'static str {
        match self {
            Self::Idle => "idle",
            Self::Running => "running",
            Self::Succeeded => "succeeded",
            Self::Failed => "failed",
            Self::Aborted => "aborted",
        }
    }

    /// Whether the run has ended.
    #[must_use]
    pub const fn ended(self) -> bool {
        matches!(self, Self::Succeeded | Self::Failed | Self::Aborted)
    }
}

/// What a request asks.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum Op {
    /// Start a procedure.
    Start,
    /// Abort the running run.
    Abort,
}

impl Op {
    /// Every op, in code order.
    pub const ALL: [Self; 2] = [Self::Start, Self::Abort];

    /// The op's code in a request.
    #[must_use]
    pub const fn code(self) -> u32 {
        match self {
            Self::Start => 1,
            Self::Abort => 2,
        }
    }

    /// The op a code names, if any.
    #[must_use]
    pub const fn from_code(code: u32) -> Option<Self> {
        match code {
            1 => Some(Self::Start),
            2 => Some(Self::Abort),
            _ => None,
        }
    }

    /// The op's word.
    #[must_use]
    pub const fn as_str(self) -> &'static str {
        match self {
            Self::Start => "start",
            Self::Abort => "abort",
        }
    }
}

/// A response's status: `end_effector.shm/1`'s codes and words.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum Status {
    /// Done.
    Ok,
    /// Refused: a run stands, the lane is granted, the daemon is absent, or
    /// the device is not in the state the procedure needs.
    Refused,
    /// A procedure the provider does not declare.
    Unprocessable,
    /// The device cannot be calibrated now.
    Unavailable,
    /// The device failed.
    Device,
    /// The device did not answer in time.
    Timeout,
    /// For another provider instance or descriptor generation, or past its
    /// start deadline: not executed.
    StaleTarget,
    /// Malformed.
    Invalid,
}

impl Status {
    /// Every status, in code order.
    pub const ALL: [Self; 8] = [
        Self::Ok,
        Self::Refused,
        Self::Unprocessable,
        Self::Unavailable,
        Self::Device,
        Self::Timeout,
        Self::StaleTarget,
        Self::Invalid,
    ];

    /// The status's code in a response.
    #[must_use]
    pub const fn code(self) -> u32 {
        match self {
            Self::Ok => 0,
            Self::Refused => 1,
            Self::Unprocessable => 2,
            Self::Unavailable => 3,
            Self::Device => 4,
            Self::Timeout => 5,
            Self::StaleTarget => 6,
            Self::Invalid => 7,
        }
    }

    /// The status a code names, if any.
    #[must_use]
    pub const fn from_code(code: u32) -> Option<Self> {
        match code {
            0 => Some(Self::Ok),
            1 => Some(Self::Refused),
            2 => Some(Self::Unprocessable),
            3 => Some(Self::Unavailable),
            4 => Some(Self::Device),
            5 => Some(Self::Timeout),
            6 => Some(Self::StaleTarget),
            7 => Some(Self::Invalid),
            _ => None,
        }
    }

    /// The status's word.
    #[must_use]
    pub const fn as_str(self) -> &'static str {
        match self {
            Self::Ok => "ok",
            Self::Refused => "refused",
            Self::Unprocessable => "unprocessable",
            Self::Unavailable => "unavailable",
            Self::Device => "device",
            Self::Timeout => "timeout",
            Self::StaleTarget => "stale_target",
            Self::Invalid => "invalid",
        }
    }
}

/// Nanoseconds on this host's `CLOCK_MONOTONIC`, the clock of every
/// `mono_ns` field.
#[must_use]
pub fn monotonic_ns() -> u64 {
    let now = rustix::time::clock_gettime(rustix::time::ClockId::Monotonic);
    let secs = u64::try_from(now.tv_sec).unwrap_or(0);
    let nanos = u64::try_from(now.tv_nsec).unwrap_or(0);
    secs.saturating_mul(1_000_000_000).saturating_add(nanos)
}

/// A random non-zero `u64`: an instance id or a run id.
#[must_use]
pub fn random_nonzero() -> u64 {
    use std::hash::{BuildHasher, Hasher};
    loop {
        let mut hasher = std::collections::hash_map::RandomState::new().build_hasher();
        hasher.write_u64(monotonic_ns());
        hasher.write_u32(std::process::id());
        let value = hasher.finish();
        if value != 0 {
            return value;
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn pinned_iceoryx2_version_matches_the_workspace_manifest() {
        let manifest = std::fs::read_to_string(
            std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("../../Cargo.toml"),
        )
        .expect("read the workspace manifest");
        let expected = format!("iceoryx2 = \"={ICEORYX2_VERSION}\"");
        assert!(manifest.contains(&expected), "{expected}");
    }

    #[test]
    fn codes_round_trip() {
        for state in RunState::ALL {
            assert_eq!(RunState::from_code(state.code()), Some(state));
        }
        assert_eq!(RunState::from_code(5), None);
        for op in Op::ALL {
            assert_eq!(Op::from_code(op.code()), Some(op));
        }
        assert_eq!(Op::from_code(0), None);
        for status in Status::ALL {
            assert_eq!(Status::from_code(status.code()), Some(status));
        }
        assert_eq!(Status::from_code(8), None);
        assert!(RunState::Aborted.ended() && !RunState::Running.ended());
    }
}
