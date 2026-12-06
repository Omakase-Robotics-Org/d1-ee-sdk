//! The fixed-size iceoryx2 messages of `end_effector_calibration.shm/1`.
//!
//! The conventions are `end_effector.shm/1`'s: `#[repr(C)]`, little-endian,
//! explicit `reserved` words and no implicit padding, text NUL-padded UTF-8,
//! and a type name carrying the contract's major (`omakase_eecal_v1_*`).

// The derive emits an `unsafe impl ZeroCopySend`: the promise that the type
// is self-contained plain data with a stable layout, which every message
// here is by construction (`#[repr(C)]`, integers and byte arrays only).
#![allow(unsafe_code)]

use iceoryx2::prelude::ZeroCopySend;

use crate::{MESSAGE_LEN, PROCEDURE_LEN, PROCEDURES_LEN, RUN_LEN};

/// A provider's calibration report, on `<base>/calibration` (provider to
/// daemon).
#[derive(Debug, Clone, Copy, PartialEq, Eq, ZeroCopySend)]
#[repr(C)]
#[type_name("omakase_eecal_v1_Report")]
pub struct Report {
    /// [`crate::SCHEMA_VERSION`].
    pub schema_version: u32,
    /// The newest run's [`crate::RunState::code`]; idle without a run.
    pub state: u32,
    /// The provider instance, as its `end_effector.shm/1` messages carry it.
    pub instance_id: u64,
    /// Per instance, strictly increasing from 1.
    pub seq: u64,
    /// `CLOCK_MONOTONIC` nanoseconds at publish.
    pub mono_ns: u64,
    /// The descriptor generation the report stands for.
    pub descriptor_generation: u64,
    /// The newest run's id, as the daemon drew it; zero when idle.
    pub run_id: u64,
    /// The bytes of `procedures` in use.
    pub procedures_len: u32,
    /// The bytes of `run` in use; zero when idle.
    pub run_len: u32,
    /// The declared procedures, a UTF-8 JSON array.
    pub procedures: [u8; PROCEDURES_LEN],
    /// The newest run, a UTF-8 JSON object.
    pub run: [u8; RUN_LEN],
}

/// The daemon's request, on `<base>/calibration_request` (daemon to
/// provider).
#[derive(Debug, Clone, Copy, PartialEq, Eq, ZeroCopySend)]
#[repr(C)]
#[type_name("omakase_eecal_v1_Request")]
pub struct Request {
    /// [`crate::SCHEMA_VERSION`].
    pub schema_version: u32,
    /// [`crate::Op::code`].
    pub op: u32,
    /// The daemon instance.
    pub instance_id: u64,
    /// Per daemon instance, strictly increasing from 1.
    pub seq: u64,
    /// `CLOCK_MONOTONIC` nanoseconds at issue.
    pub mono_ns: u64,
    /// The provider instance the request is for (a start only).
    pub target_instance_id: u64,
    /// The descriptor generation the request was made against (a start
    /// only).
    pub descriptor_generation: u64,
    /// A start is not started after this `CLOCK_MONOTONIC` time (a start
    /// only).
    pub start_by_mono_ns: u64,
    /// A start: the new run's id, non-zero. An abort: the run to abort, or
    /// zero for whatever runs.
    pub run_id: u64,
    /// The procedure's id (a start only).
    pub procedure: [u8; PROCEDURE_LEN],
}

/// The provider's answer to a [`Request`].
#[derive(Debug, Clone, Copy, PartialEq, Eq, ZeroCopySend)]
#[repr(C)]
#[type_name("omakase_eecal_v1_Response")]
pub struct Response {
    /// [`crate::SCHEMA_VERSION`].
    pub schema_version: u32,
    /// [`crate::Status::code`].
    pub status: u32,
    /// The provider instance.
    pub instance_id: u64,
    /// Per provider instance, strictly increasing from 1.
    pub seq: u64,
    /// `CLOCK_MONOTONIC` nanoseconds at answer.
    pub mono_ns: u64,
    /// The run the answer concerns: the run started, the run aborted, or
    /// zero.
    pub run_id: u64,
    /// Why, unless `ok`.
    pub message: [u8; MESSAGE_LEN],
}

/// The iceoryx2 type name of `T`.
#[must_use]
pub fn type_name<T: ZeroCopySend>() -> &'static str {
    // SAFETY: `type_name` has no precondition for the caller; it is unsafe
    // only to implement.
    unsafe { T::type_name() }
}

/// Every field zero, for the three messages.
pub trait Zeroed: Sized {
    /// Every field zero (every text empty).
    #[must_use]
    fn zeroed() -> Self {
        // SAFETY: every implementor is a `#[repr(C)]` struct of integers and
        // byte arrays, for which all-zero bytes are valid.
        unsafe { core::mem::zeroed() }
    }
}

impl Zeroed for Report {}
impl Zeroed for Request {}
impl Zeroed for Response {}
