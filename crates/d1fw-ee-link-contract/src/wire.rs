//! The fixed-size message of `end_effector_link.shm/1`.
//!
//! The conventions are `end_effector.shm/1`'s: `#[repr(C)]`, little-endian,
//! explicit `reserved` words and no implicit padding, text NUL-padded UTF-8,
//! and a type name carrying the contract's major (`omakase_eelink_v1_*`).

// The derive emits an `unsafe impl ZeroCopySend`: the promise that the type
// is self-contained plain data with a stable layout, which the report is by
// construction (`#[repr(C)]`, integers and arrays of them only).
#![allow(unsafe_code)]

use iceoryx2::prelude::ZeroCopySend;

use crate::{
    DRIVER_LEN, MODEL_LEN, PROTOCOL_LEN, PROVIDER_LEN, RESERVED_WORDS, TRANSPORT_LEN, VERSION_LEN,
};

/// A provider's link report, on `<base>/link` (provider to daemon).
#[derive(Debug, Clone, Copy, PartialEq, Eq, ZeroCopySend)]
#[repr(C)]
#[type_name("omakase_eelink_v1_Report")]
pub struct Report {
    /// [`crate::SCHEMA_VERSION`].
    pub schema_version: u32,
    /// `LINK_*` bits; every other bit zero.
    pub flags: u32,
    /// The provider instance, as its `end_effector.shm/1` descriptor
    /// carries it.
    pub instance_id: u64,
    /// Per instance, strictly increasing from 1.
    pub seq: u64,
    /// `CLOCK_MONOTONIC` nanoseconds at publish.
    pub mono_ns: u64,
    /// The descriptor generation in force when the provider's part of the
    /// report was produced.
    pub descriptor_generation: u64,
    /// Device frames counted: received from the device over `transport`,
    /// decoded, and newer than the previous counted frame by the device's
    /// own sequence or timestamp.
    pub readings: u64,
    /// `CLOCK_MONOTONIC` nanoseconds at receipt of the newest counted frame;
    /// `0` before the first.
    pub last_reading_mono_ns: u64,
    /// Zero.
    pub reserved: [u64; RESERVED_WORDS],
    /// The bus the provider opened: one token of the manifest's
    /// `models[].links` vocabulary other than `flange`.
    pub transport: [u8; TRANSPORT_LEN],
    /// A display token for the wire protocol on that bus (`rs485`, `udp`);
    /// [`crate::SIM_PROTOCOL`] only with [`LINK_SIMULATED`].
    pub protocol: [u8; PROTOCOL_LEN],
    /// The provider id (the manifest's `id`).
    pub provider: [u8; PROVIDER_LEN],
    /// The provider release (the manifest's `version`).
    pub version: [u8; VERSION_LEN],
    /// The descriptor's `driver`.
    pub driver: [u8; DRIVER_LEN],
    /// The descriptor's `model`.
    pub model: [u8; MODEL_LEN],
}

/// [`Report::flags`]: the readings come from a simulated source, not a
/// device. Such a report is never a proof on a robot's real backend.
pub const LINK_SIMULATED: u32 = 1 << 0;
/// Every flag bit schema 1 defines.
pub const FLAGS_ALL: u32 = LINK_SIMULATED;

/// The iceoryx2 type name of `T`.
#[must_use]
pub fn type_name<T: ZeroCopySend>() -> &'static str {
    // SAFETY: `type_name` has no precondition for the caller; it is unsafe
    // only to implement, since a wrong name lets two different types share a
    // service.
    unsafe { T::type_name() }
}

impl Report {
    /// Every field zero (every text empty).
    #[must_use]
    pub fn zeroed() -> Self {
        // SAFETY: every field is an integer or an array of integers, for
        // which the all-zero bit pattern is valid.
        unsafe { core::mem::zeroed() }
    }
}
