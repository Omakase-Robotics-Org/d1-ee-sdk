//! The `end_effector_link.shm/1` contract: the direct-link report.
//!
//! A **direct-link** end effector is served to `d1-firmwared` over
//! `end_effector.shm/1` like any other, but its provider reaches the device
//! itself, over a bus of the robot's computer (CAN, CAN FD, a USB serial
//! adapter, Ethernet), instead of through the daemon's relay of the arm's
//! flange channel (the **flange link**, `flange_bus.shm/1`). The daemon then
//! sees no device traffic of its own, so the provider publishes, on the
//! sibling service `<base>/link`, a **link report**: which bus it opened,
//! who it is, and a counter of the frames it received from the device with
//! the receipt time of the newest one. The daemon takes the side as present
//! only while that counter advances with fresh receipt times.
//!
//! The normative text is `spec/end_effector_link.shm/1.md` at the repository
//! root, and the byte layout is pinned by
//! `spec/end_effector_link.shm/1.layout.json`, which [`layout::document`]
//! must reproduce exactly. The contract shares the shared-memory root and
//! the `CLOCK_MONOTONIC` clock of `end_effector.shm/1` and versions on its
//! own (type names `omakase_eelink_v1_*`); `end_effector.shm/1` is not
//! changed by it.
//!
//! # Shape
//!
//! - [`wire`] — the one `#[repr(C)]` message, [`wire::Report`], and its bit.
//! - [`model`] — the provider's part of a report ([`model::LinkReport`]),
//!   the whole decoded sample ([`model::Sample`]), the strict decode and
//!   the daemon's checks of a sample in order and of a proof.
//! - [`names`] — the service name under a side's base.
//! - [`ports`] — the service's iceoryx2 settings.
//! - [`layout`] — the machine-readable layout and its pin.

pub mod layout;
pub mod model;
pub mod names;
pub mod ports;
pub mod wire;

/// The contract's name and major version, as documents and logs cite it.
pub const CONTRACT: &str = "end_effector_link.shm/1";

/// The value of `schema_version` in every report of this contract.
pub const SCHEMA_VERSION: u32 = 1;

/// The iceoryx2 version this contract is pinned to, as every iceoryx2
/// participant of the suite is.
pub const ICEORYX2_VERSION: &str = "0.9.3";

/// The byte capacity of `transport`.
pub const TRANSPORT_LEN: usize = 32;
/// The byte capacity of `protocol`.
pub const PROTOCOL_LEN: usize = 32;
/// The byte capacity of `provider`.
pub const PROVIDER_LEN: usize = 96;
/// The byte capacity of `version`.
pub const VERSION_LEN: usize = 32;
/// The byte capacity of `driver`: the descriptor's and the manifest's limit
/// for a driver name (`end_effector.shm/1` `NAME_LEN`), so every declarable
/// driver can be reported.
pub const DRIVER_LEN: usize = 64;
/// The byte capacity of `model`, the descriptor's and the manifest's limit
/// for a model id as for `driver`.
pub const MODEL_LEN: usize = 64;
/// The number of `u64` words of `reserved`.
pub const RESERVED_WORDS: usize = 4;

/// The `protocol` a simulated source names; it requires
/// [`wire::LINK_SIMULATED`].
pub const SIM_PROTOCOL: &str = "sim";

/// How often the provider runtime publishes a report, milliseconds,
/// whatever the state period.
pub const LINK_PERIOD_MS: u64 = 20;

/// The oldest a report's newest reading may be at receipt for the report to
/// be a proof, milliseconds: the slowest device rate admitted is 5 Hz.
pub const MAX_READING_AGE_MS: u64 = 200;

/// How far a stamp may lie ahead of the receiver's clock at receipt before
/// the sample is refused, milliseconds.
pub const CLOCK_TOLERANCE_MS: u64 = 1;

/// Consecutive proofs before the daemon takes the side as present.
pub const ACQUIRE_PROOFS: u32 = 5;

/// The longest gap between two consecutive proofs of an acquisition,
/// milliseconds.
pub const PROOF_SPACING_MS: u64 = 200;

/// How long after the last proof the side stays present, milliseconds.
pub const GRACE_MS: u64 = 300;

#[cfg(test)]
mod tests {
    use super::ICEORYX2_VERSION;

    #[test]
    fn pinned_iceoryx2_version_matches_the_workspace_manifest() {
        let manifest = std::fs::read_to_string(
            std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("../../Cargo.toml"),
        )
        .expect("read the workspace manifest");
        let expected = format!("iceoryx2 = \"={ICEORYX2_VERSION}\"");
        assert!(
            manifest.contains(&expected),
            "the workspace manifest must pin {expected}"
        );
    }
}
