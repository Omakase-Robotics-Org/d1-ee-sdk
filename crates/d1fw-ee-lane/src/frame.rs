//! The lane datagram: one [`Command`] per datagram, 320 bytes,
//! little-endian.
//!
//! The struct is `#[repr(C)]` so its layout can be computed and pinned
//! ([`crate::layout`]), but it never crosses the wire as a cast: a writer
//! encodes it field by field ([`Command::encode`]) and the provider decodes
//! it field by field ([`Command::decode`]), so a writer in any language packs
//! the same bytes from the table in the contract text.

use crate::{MAX_JOINTS, Mode, SCHEMA_VERSION};

/// The size of a lane datagram, bytes.
pub const COMMAND_LEN: usize = 320;

/// One lane command, as the writer stamps it.
#[derive(Debug, Clone, Copy, PartialEq)]
#[repr(C)]
pub struct Command {
    /// [`SCHEMA_VERSION`].
    pub schema_version: u32,
    /// [`Mode::code`]: `1` joints.
    pub mode: u32,
    /// The writer's instance: a random non-zero value it draws once per
    /// process start.
    pub sender_instance_id: u64,
    /// Per writer instance, strictly increasing from 1.
    pub seq: u64,
    /// `CLOCK_MONOTONIC` nanoseconds when the writer produced the datagram.
    pub mono_ns: u64,
    /// The grant generation the writer holds (`lane_control.generation`).
    pub generation: u64,
    /// The grant's token, as the daemon's grant answer gave it.
    pub lane_token: u64,
    /// The writer's wall-clock microseconds for the targets: strictly
    /// increasing within one grant generation.
    pub timestamp_us: u64,
    /// The writer's promise: its next command (a new target, or the same one
    /// again) follows within this many milliseconds.
    pub keepalive_ms: u32,
    /// How many of `targets` are meaningful.
    pub joint_count: u32,
    /// One target per declared joint, in the descriptor's joint order and
    /// units; entries from `joint_count` on are zero.
    pub targets: [f64; MAX_JOINTS],
}

const _: () = assert!(core::mem::size_of::<Command>() == COMMAND_LEN);

/// Why a datagram is not a command.
#[derive(Debug, Clone, PartialEq, Eq, thiserror::Error)]
pub enum FrameError {
    /// The datagram is not [`COMMAND_LEN`] bytes.
    #[error("a lane datagram is {COMMAND_LEN} bytes, this one is {0}")]
    Length(usize),
    /// `schema_version` is not [`SCHEMA_VERSION`].
    #[error("schema_version {0} is not {SCHEMA_VERSION}")]
    SchemaVersion(u32),
    /// `mode` names no mode of this version.
    #[error("mode {0} is not a lane mode of this version")]
    Mode(u32),
    /// `joint_count` exceeds [`MAX_JOINTS`].
    #[error("joint_count {0} exceeds {MAX_JOINTS}")]
    JointCount(u32),
    /// A zero instance id or seq.
    #[error("{0} must not be zero")]
    Zero(&'static str),
    /// A target past `joint_count` is not zero.
    #[error("target {0} lies past joint_count and is not zero")]
    Trailing(usize),
}

fn u32_at(bytes: &[u8], offset: usize) -> u32 {
    let mut word = [0_u8; 4];
    word.copy_from_slice(&bytes[offset..offset + 4]);
    u32::from_le_bytes(word)
}

fn u64_at(bytes: &[u8], offset: usize) -> u64 {
    let mut word = [0_u8; 8];
    word.copy_from_slice(&bytes[offset..offset + 8]);
    u64::from_le_bytes(word)
}

impl Command {
    /// A joints command for `targets` (at most [`MAX_JOINTS`]).
    ///
    /// # Panics
    ///
    /// When `targets` holds more than [`MAX_JOINTS`] values.
    #[must_use]
    #[allow(clippy::too_many_arguments)]
    pub fn joints(
        sender_instance_id: u64,
        seq: u64,
        mono_ns: u64,
        generation: u64,
        lane_token: u64,
        timestamp_us: u64,
        keepalive_ms: u32,
        targets: &[f64],
    ) -> Self {
        assert!(targets.len() <= MAX_JOINTS, "too many targets");
        let mut padded = [0.0; MAX_JOINTS];
        padded[..targets.len()].copy_from_slice(targets);
        Self {
            schema_version: SCHEMA_VERSION,
            mode: Mode::Joints.code(),
            sender_instance_id,
            seq,
            mono_ns,
            generation,
            lane_token,
            timestamp_us,
            keepalive_ms,
            joint_count: u32::try_from(targets.len()).unwrap_or(0),
            targets: padded,
        }
    }

    /// The targets `joint_count` names.
    #[must_use]
    pub fn targets(&self) -> &[f64] {
        let count = usize::try_from(self.joint_count)
            .unwrap_or(0)
            .min(MAX_JOINTS);
        &self.targets[..count]
    }

    /// The datagram's bytes.
    #[must_use]
    pub fn encode(&self) -> [u8; COMMAND_LEN] {
        let mut bytes = [0_u8; COMMAND_LEN];
        bytes[0..4].copy_from_slice(&self.schema_version.to_le_bytes());
        bytes[4..8].copy_from_slice(&self.mode.to_le_bytes());
        bytes[8..16].copy_from_slice(&self.sender_instance_id.to_le_bytes());
        bytes[16..24].copy_from_slice(&self.seq.to_le_bytes());
        bytes[24..32].copy_from_slice(&self.mono_ns.to_le_bytes());
        bytes[32..40].copy_from_slice(&self.generation.to_le_bytes());
        bytes[40..48].copy_from_slice(&self.lane_token.to_le_bytes());
        bytes[48..56].copy_from_slice(&self.timestamp_us.to_le_bytes());
        bytes[56..60].copy_from_slice(&self.keepalive_ms.to_le_bytes());
        bytes[60..64].copy_from_slice(&self.joint_count.to_le_bytes());
        for (index, target) in self.targets.iter().enumerate() {
            let offset = 64 + index * 8;
            bytes[offset..offset + 8].copy_from_slice(&target.to_le_bytes());
        }
        bytes
    }

    /// Decode one datagram, refusing anything the contract's §3 refuses
    /// before the provider's rules (§5) judge it.
    ///
    /// # Errors
    ///
    /// [`FrameError`] naming the first defect.
    pub fn decode(bytes: &[u8]) -> Result<Self, FrameError> {
        if bytes.len() != COMMAND_LEN {
            return Err(FrameError::Length(bytes.len()));
        }
        let schema_version = u32_at(bytes, 0);
        if schema_version != SCHEMA_VERSION {
            return Err(FrameError::SchemaVersion(schema_version));
        }
        let mode = u32_at(bytes, 4);
        if Mode::from_code(mode).is_none() {
            return Err(FrameError::Mode(mode));
        }
        let joint_count = u32_at(bytes, 60);
        let count = usize::try_from(joint_count).unwrap_or(usize::MAX);
        if count > MAX_JOINTS {
            return Err(FrameError::JointCount(joint_count));
        }
        let mut targets = [0.0; MAX_JOINTS];
        for (index, target) in targets.iter_mut().enumerate() {
            *target = f64::from_bits(u64_at(bytes, 64 + index * 8));
            if index >= count && target.to_bits() != 0 {
                return Err(FrameError::Trailing(index));
            }
        }
        let command = Self {
            schema_version,
            mode,
            sender_instance_id: u64_at(bytes, 8),
            seq: u64_at(bytes, 16),
            mono_ns: u64_at(bytes, 24),
            generation: u64_at(bytes, 32),
            lane_token: u64_at(bytes, 40),
            timestamp_us: u64_at(bytes, 48),
            keepalive_ms: u32_at(bytes, 56),
            joint_count,
            targets,
        };
        if command.sender_instance_id == 0 {
            return Err(FrameError::Zero("sender_instance_id"));
        }
        if command.seq == 0 {
            return Err(FrameError::Zero("seq"));
        }
        Ok(command)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn sample() -> Command {
        Command::joints(
            7,
            3,
            1_000,
            4,
            0xfeed,
            1_700_000_000_000_000,
            500,
            &[0.1, -0.2, 0.3],
        )
    }

    #[test]
    fn a_command_round_trips_through_its_bytes() {
        let command = sample();
        let bytes = command.encode();
        assert_eq!(bytes.len(), COMMAND_LEN);
        assert_eq!(Command::decode(&bytes), Ok(command));
        assert_eq!(command.targets(), &[0.1, -0.2, 0.3]);
    }

    #[test]
    fn the_fields_sit_where_the_contract_says() {
        let bytes = sample().encode();
        assert_eq!(&bytes[0..4], &1_u32.to_le_bytes());
        assert_eq!(&bytes[4..8], &1_u32.to_le_bytes());
        assert_eq!(&bytes[8..16], &7_u64.to_le_bytes());
        assert_eq!(&bytes[32..40], &4_u64.to_le_bytes());
        assert_eq!(&bytes[40..48], &0xfeed_u64.to_le_bytes());
        assert_eq!(&bytes[56..60], &500_u32.to_le_bytes());
        assert_eq!(&bytes[60..64], &3_u32.to_le_bytes());
        assert_eq!(&bytes[64..72], &0.1_f64.to_le_bytes());
        assert_eq!(core::mem::offset_of!(Command, targets), 64);
        assert_eq!(core::mem::offset_of!(Command, keepalive_ms), 56);
    }

    #[test]
    fn every_defect_is_refused_by_name() {
        let good = sample().encode();
        assert_eq!(Command::decode(&good[..319]), Err(FrameError::Length(319)));
        let mut bytes = good;
        bytes[0] = 2;
        assert_eq!(Command::decode(&bytes), Err(FrameError::SchemaVersion(2)));
        let mut bytes = good;
        bytes[4] = 9;
        assert_eq!(Command::decode(&bytes), Err(FrameError::Mode(9)));
        let mut bytes = good;
        bytes[60..64].copy_from_slice(&33_u32.to_le_bytes());
        assert_eq!(Command::decode(&bytes), Err(FrameError::JointCount(33)));
        let mut bytes = good;
        bytes[64 + 5 * 8] = 1;
        assert_eq!(Command::decode(&bytes), Err(FrameError::Trailing(5)));
        let mut bytes = good;
        bytes[8..16].fill(0);
        assert_eq!(
            Command::decode(&bytes),
            Err(FrameError::Zero("sender_instance_id"))
        );
        let mut bytes = good;
        bytes[16..24].fill(0);
        assert_eq!(Command::decode(&bytes), Err(FrameError::Zero("seq")));
    }
}
