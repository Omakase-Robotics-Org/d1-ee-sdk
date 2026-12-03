//! The fixed-size iceoryx2 messages of `end_effector_lane.shm/1`.
//!
//! The conventions are `end_effector.shm/1`'s: `#[repr(C)]`, little-endian,
//! explicit `reserved` words and no implicit padding, text NUL-padded UTF-8,
//! and a type name carrying the contract's major (`omakase_eelane_v1_*`).

// The derive emits an `unsafe impl ZeroCopySend`: the promise that the type
// is self-contained plain data with a stable layout, which every message
// here is by construction (`#[repr(C)]`, integers, floats and arrays of
// them only).
#![allow(unsafe_code)]

use iceoryx2::prelude::ZeroCopySend;

use crate::{ENDPOINT_LEN, HOLDER_LEN, MAX_JOINTS};

/// A provider's offer of a lane, on `<base>/lane_offer` (provider to
/// daemon).
#[derive(Debug, Clone, Copy, PartialEq, Eq, ZeroCopySend)]
#[repr(C)]
#[type_name("omakase_eelane_v1_Offer")]
pub struct Offer {
    /// [`crate::SCHEMA_VERSION`].
    pub schema_version: u32,
    /// The modes offered, one bit each ([`crate::Mode::bit`]).
    pub modes: u32,
    /// The provider instance, as its `end_effector.shm/1` messages carry it.
    pub instance_id: u64,
    /// Per instance, strictly increasing from 1.
    pub seq: u64,
    /// `CLOCK_MONOTONIC` nanoseconds at publish.
    pub mono_ns: u64,
    /// The descriptor generation the offer stands for.
    pub descriptor_generation: u64,
    /// The longest keep-alive a command may name, milliseconds.
    pub max_keepalive_ms: u32,
    /// Zero.
    pub reserved: u32,
    /// The absolute path of the provider's datagram socket.
    pub endpoint: [u8; ENDPOINT_LEN],
}

/// The daemon's authority over a side's lane, on `<base>/lane_control`
/// (daemon to provider).
#[derive(Debug, Clone, Copy, PartialEq, Eq, ZeroCopySend)]
#[repr(C)]
#[type_name("omakase_eelane_v1_Control")]
pub struct Control {
    /// [`crate::SCHEMA_VERSION`].
    pub schema_version: u32,
    /// [`CONTROL_KILL_LATCHED`] and [`CONTROL_GRANTED`].
    pub flags: u32,
    /// The daemon instance.
    pub instance_id: u64,
    /// Per daemon instance, strictly increasing from 1.
    pub seq: u64,
    /// `CLOCK_MONOTONIC` nanoseconds at publish.
    pub mono_ns: u64,
    /// The grant generation: rises on every grant, release and revocation.
    pub generation: u64,
    /// The live grant's token; zero without [`CONTROL_GRANTED`].
    pub lane_token: u64,
    /// The side's stop generation, as `end_effector.shm/1` `control` carries
    /// it.
    pub stop_generation: u64,
    /// The provider instance whose offer the grant was made against; zero
    /// without [`CONTROL_GRANTED`].
    pub target_instance_id: u64,
    /// The granted mode's code; zero without [`CONTROL_GRANTED`].
    pub mode: u32,
    /// The daemon's publishing period, milliseconds (informative).
    pub period_ms: u32,
    /// The holder's name; empty without [`CONTROL_GRANTED`].
    pub holder: [u8; HOLDER_LEN],
}

/// [`Control::flags`]: the daemon's end-effector soft-kill latch stands.
pub const CONTROL_KILL_LATCHED: u32 = 1 << 0;
/// [`Control::flags`]: the lane is granted.
pub const CONTROL_GRANTED: u32 = 1 << 1;
/// Every control flag schema 1 defines.
pub const CONTROL_FLAGS_ALL: u32 = CONTROL_KILL_LATCHED | CONTROL_GRANTED;

/// A provider's verdict on one datagram, or on its lane, on
/// `<base>/lane_echo` (provider to the daemon and observers).
#[derive(Debug, Clone, Copy, PartialEq, ZeroCopySend)]
#[repr(C)]
#[type_name("omakase_eelane_v1_Echo")]
pub struct Echo {
    /// [`crate::SCHEMA_VERSION`].
    pub schema_version: u32,
    /// [`crate::gate::Verdict::code`].
    pub verdict: u32,
    /// The provider instance.
    pub instance_id: u64,
    /// Per instance, strictly increasing from 1.
    pub seq: u64,
    /// `CLOCK_MONOTONIC` nanoseconds when the verdict was reached.
    pub mono_ns: u64,
    /// The command's grant generation; zero for a malformed datagram.
    pub generation: u64,
    /// The command's writer instance; zero for a malformed datagram.
    pub sender_instance_id: u64,
    /// The command's seq; zero for a malformed datagram.
    pub sender_seq: u64,
    /// The command's `timestamp_us`; zero for a malformed datagram.
    pub timestamp_us: u64,
    /// The number of `targets`: the command's for an accepted command and a
    /// lapse (the last one followed), zero otherwise.
    pub joint_count: u32,
    /// Zero.
    pub reserved: u32,
    /// The delivered targets, as `joint_count` says.
    pub targets: [f64; MAX_JOINTS],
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
        // SAFETY: every implementor is a `#[repr(C)]` struct of integers,
        // floats and arrays of them, for which all-zero bytes are valid.
        unsafe { core::mem::zeroed() }
    }
}

impl Zeroed for Offer {}
impl Zeroed for Control {}
impl Zeroed for Echo {}
