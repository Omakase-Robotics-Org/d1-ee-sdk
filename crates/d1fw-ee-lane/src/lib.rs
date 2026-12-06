//! The `end_effector_lane.shm/1` contract: a direct command lane into an
//! end-effector provider.
//!
//! An end effector on a D1 is served by its own process, the **provider**,
//! to `d1-firmwared`, the **daemon** (`end_effector.shm/1`). The daemon keeps
//! the control plane of every end effector: its descriptor and state, the
//! soft-kill latch, the stop, the common openness command, and who may
//! command what. High-rate joint targets of a dexterous end effector (a
//! five-finger hand's twenty joints at tens of hertz) do not need to pass
//! through the daemon: their only consumer is the provider. This contract
//! carries them from one **writer** (a teleoperation server, a policy) to
//! the provider directly, over a Unix datagram socket the provider binds,
//! while the daemon decides who that writer is.
//!
//! - The provider **offers** a lane on `<base>/lane_offer`: the socket's
//!   path and the longest keep-alive it accepts.
//! - The daemon **grants** it on `<base>/lane_control`: the holder, a grant
//!   `generation`, a random `lane_token`, the soft-kill latch bit and the
//!   stop generation. Every release, stop, soft kill and loss of the arm
//!   lease raises the generation, which invalidates the grant.
//! - The writer sends [`frame::Command`] datagrams carrying the generation
//!   and the token; the provider's [`gate::Gate`] accepts one only while the
//!   grant it names is the live one, the latch is clear, no stop has spent
//!   it, and the targets pass the checks the daemon used to make.
//! - The provider publishes a verdict for every datagram on
//!   `<base>/lane_echo`, with the targets of every accepted one, so the
//!   commanded joints are observable (and recordable) where they take
//!   effect.
//!
//! The normative text is `spec/end_effector_lane.shm/1.md` at the repository
//! root; the byte layout is pinned by `spec/end_effector_lane.shm/1.layout.json`
//! ([`layout`], feature `shm`). `end_effector.shm/1` is not changed: the lane
//! is an additive sibling, and a provider that offers none is served exactly
//! as before.
//!
//! # Shape
//!
//! - [`frame`] — the lane datagram and its strict codec (no iceoryx2).
//! - [`sender`] — the writer's side of the socket (no iceoryx2).
//! - [`gate`] — the provider's rules, on an injected clock.
//! - [`endpoint`] — the provider's side of the socket.
//! - [`model`] — the decoded offer, control and echo (feature `shm`).
//! - [`wire`], [`ports`], [`names`], [`layout`] — the iceoryx2 messages,
//!   their services and the machine-readable layout (feature `shm`).

pub mod endpoint;
pub mod frame;
pub mod gate;
pub mod sender;

#[cfg(feature = "shm")]
pub mod layout;
#[cfg(feature = "shm")]
pub mod model;
#[cfg(feature = "shm")]
pub mod names;
#[cfg(feature = "shm")]
pub mod ports;
#[cfg(feature = "shm")]
pub mod wire;

/// The contract's name and major version, as documents and logs cite it.
pub const CONTRACT: &str = "end_effector_lane.shm/1";

/// The value of `schema_version` in every message and datagram.
pub const SCHEMA_VERSION: u32 = 1;

/// The iceoryx2 version the contract's services are pinned to.
pub const ICEORYX2_VERSION: &str = "0.9.3";

/// The most joints a command carries: `end_effector.shm/1`'s limit.
pub const MAX_JOINTS: usize = 32;

/// The byte capacity of the offer's `endpoint`.
pub const ENDPOINT_LEN: usize = 112;

/// The longest endpoint path, bytes: the Linux `sun_path` capacity less its
/// terminating NUL.
pub const MAX_ENDPOINT_BYTES: usize = 107;

/// The byte capacity of the control's `holder`.
pub const HOLDER_LEN: usize = 64;

/// How often the daemon publishes `lane_control`, milliseconds, besides at
/// once on every change.
pub const CONTROL_PERIOD_MS: u64 = 100;

/// How long without a `lane_control` sample before a provider refuses every
/// lane command, milliseconds.
pub const CONTROL_ABSENT_MS: u64 = 500;

/// How often a provider republishes its offer, milliseconds.
pub const OFFER_PERIOD_MS: u64 = 500;

/// How long after a provider's newest offer the daemon takes the lane as
/// withdrawn, milliseconds.
pub const OFFER_STALE_MS: u64 = 1500;

/// How old a command may be when the provider receives it, milliseconds,
/// from its `mono_ns`: `end_effector.shm/1`'s joints age limit.
pub const MAX_AGE_MS: u64 = 200;

/// How far a command's `mono_ns` may lie ahead of the provider's clock at
/// receipt, milliseconds. Both read one host's `CLOCK_MONOTONIC`.
pub const FUTURE_TOLERANCE_MS: u64 = 1;

/// The shortest keep-alive a command may name, milliseconds.
pub const MIN_KEEPALIVE_MS: u32 = 20;

/// The longest keep-alive an offer may admit, milliseconds.
pub const MAX_KEEPALIVE_MS: u32 = 2000;

/// The keep-alive ceiling a provider offers unless it chooses another,
/// milliseconds.
pub const DEFAULT_MAX_KEEPALIVE_MS: u32 = 1000;

/// The directory the lane sockets live in on a robot.
pub const DEFAULT_ENDPOINT_DIR: &str = "/run/d1-ee-lane";

/// The mode a provider gives its socket: the provider's account and the
/// directory's group (`d1-ee-lane` on a robot) may send.
pub const DEFAULT_SOCKET_MODE: u32 = 0o660;

/// The socket of the side `side` (`a` or `b`) under [`DEFAULT_ENDPOINT_DIR`].
#[must_use]
pub fn default_endpoint(side: &str) -> std::path::PathBuf {
    std::path::Path::new(DEFAULT_ENDPOINT_DIR).join(format!("{side}.sock"))
}

/// What a lane carries. Version 1 defines one mode.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum Mode {
    /// One target per declared joint of the side's descriptor
    /// (`end_effector.shm/1` `joints`), in its order and units.
    Joints,
}

impl Mode {
    /// The mode's code in a command, a control and an offer's bit set.
    #[must_use]
    pub const fn code(self) -> u32 {
        match self {
            Self::Joints => 1,
        }
    }

    /// The mode a code names, if any.
    #[must_use]
    pub const fn from_code(code: u32) -> Option<Self> {
        match code {
            1 => Some(Self::Joints),
            _ => None,
        }
    }

    /// The mode's bit in an offer's `modes`.
    #[must_use]
    pub const fn bit(self) -> u32 {
        1 << (self.code() - 1)
    }

    /// The mode's name, as the daemon's API spells it.
    #[must_use]
    pub const fn as_str(self) -> &'static str {
        match self {
            Self::Joints => "joints",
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

/// Microseconds since the Unix epoch on this host's wall clock, the clock of
/// a command's `timestamp_us` (`end_effector.shm/1`'s joints rule).
#[must_use]
pub fn wall_clock_us() -> u64 {
    std::time::SystemTime::now()
        .duration_since(std::time::UNIX_EPOCH)
        .map_or(0, |elapsed| {
            u64::try_from(elapsed.as_micros()).unwrap_or(u64::MAX)
        })
}

/// A random non-zero `u64`: an instance id or a lane token.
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
    fn the_joints_mode_is_code_one_and_bit_zero() {
        assert_eq!(Mode::Joints.code(), 1);
        assert_eq!(Mode::Joints.bit(), 1);
        assert_eq!(Mode::from_code(1), Some(Mode::Joints));
        assert_eq!(Mode::from_code(0), None);
        assert_eq!(Mode::from_code(2), None);
    }

    #[test]
    fn the_default_endpoint_fits_sun_path() {
        let path = default_endpoint("b");
        assert_eq!(path.to_str(), Some("/run/d1-ee-lane/b.sock"));
        assert!(path.as_os_str().len() <= MAX_ENDPOINT_BYTES);
    }

    #[test]
    fn random_values_are_nonzero_and_differ() {
        let a = random_nonzero();
        let b = random_nonzero();
        assert_ne!(a, 0);
        assert_ne!(a, b);
    }
}
