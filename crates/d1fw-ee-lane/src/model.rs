//! The decoded offer, control and echo, and their strict codecs.

use crate::{
    ENDPOINT_LEN, HOLDER_LEN, MAX_ENDPOINT_BYTES, MAX_JOINTS, MAX_KEEPALIVE_MS, MIN_KEEPALIVE_MS,
    Mode, SCHEMA_VERSION,
    frame::Command,
    gate::{Authority, Event, Grant, Verdict},
    monotonic_ns,
    wire::{self, CONTROL_FLAGS_ALL, CONTROL_GRANTED, CONTROL_KILL_LATCHED, Zeroed},
};

/// Why a message does not encode or decode, or a port failed.
#[derive(Debug, Clone, PartialEq, Eq, thiserror::Error)]
pub enum LaneError {
    /// A message or a value breaks a rule of the contract.
    #[error("invalid: {0}")]
    Invalid(String),
    /// iceoryx2 refused a service or a port.
    #[error("transport: {0}")]
    Transport(String),
}

fn invalid<T>(message: impl Into<String>) -> Result<T, LaneError> {
    Err(LaneError::Invalid(message.into()))
}

fn put_text(field: &mut [u8], text: &str, what: &str) -> Result<(), LaneError> {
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

fn get_text(field: &[u8], what: &str) -> Result<String, LaneError> {
    let end = field
        .iter()
        .position(|byte| *byte == 0)
        .unwrap_or(field.len());
    if field[end..].iter().any(|byte| *byte != 0) {
        return invalid(format!("{what} has bytes after its NUL padding"));
    }
    std::str::from_utf8(&field[..end])
        .map(str::to_owned)
        .map_err(|_| LaneError::Invalid(format!("{what} is not UTF-8")))
}

/// A provider's offer, decoded.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct OfferInfo {
    /// The provider instance.
    pub instance_id: u64,
    /// The descriptor generation the offer stands for.
    pub descriptor_generation: u64,
    /// The modes offered.
    pub modes: Vec<Mode>,
    /// The longest keep-alive a command may name, milliseconds.
    pub max_keepalive_ms: u32,
    /// The absolute path of the provider's datagram socket.
    pub endpoint: String,
    /// When it was published, `CLOCK_MONOTONIC` nanoseconds (0 before it is
    /// encoded).
    pub mono_ns: u64,
}

impl OfferInfo {
    fn check(&self) -> Result<(), LaneError> {
        if self.instance_id == 0 {
            return invalid("the offer's instance_id is zero");
        }
        if self.modes.is_empty() {
            return invalid("the offer names no mode");
        }
        if !(MIN_KEEPALIVE_MS..=MAX_KEEPALIVE_MS).contains(&self.max_keepalive_ms) {
            return invalid(format!(
                "max_keepalive_ms {} is outside [{MIN_KEEPALIVE_MS}, {MAX_KEEPALIVE_MS}]",
                self.max_keepalive_ms
            ));
        }
        if self.endpoint.is_empty()
            || !self.endpoint.starts_with('/')
            || self.endpoint.len() > MAX_ENDPOINT_BYTES
        {
            return invalid(format!(
                "the endpoint {:?} is not an absolute path of 1 to {MAX_ENDPOINT_BYTES} bytes",
                self.endpoint
            ));
        }
        Ok(())
    }

    /// The offer as published, stamped now.
    ///
    /// # Errors
    ///
    /// [`LaneError::Invalid`] for an offer the contract refuses.
    pub fn to_wire(&self, seq: u64) -> Result<wire::Offer, LaneError> {
        self.check()?;
        let mut message = wire::Offer::zeroed();
        message.schema_version = SCHEMA_VERSION;
        message.modes = self.modes.iter().fold(0, |bits, mode| bits | mode.bit());
        message.instance_id = self.instance_id;
        message.seq = seq;
        message.mono_ns = monotonic_ns();
        message.descriptor_generation = self.descriptor_generation;
        message.max_keepalive_ms = self.max_keepalive_ms;
        put_text(&mut message.endpoint, &self.endpoint, "endpoint")?;
        Ok(message)
    }

    /// Decode an offer.
    ///
    /// # Errors
    ///
    /// [`LaneError::Invalid`] naming the first defect.
    pub fn from_wire(message: &wire::Offer) -> Result<Self, LaneError> {
        if message.schema_version != SCHEMA_VERSION {
            return invalid(format!(
                "offer schema_version {} is not {SCHEMA_VERSION}",
                message.schema_version
            ));
        }
        let known = Mode::Joints.bit();
        if message.modes & !known != 0 {
            return invalid(format!(
                "offer modes {:#x} name an unknown mode",
                message.modes
            ));
        }
        let modes = [Mode::Joints]
            .into_iter()
            .filter(|mode| message.modes & mode.bit() != 0)
            .collect();
        let offer = Self {
            instance_id: message.instance_id,
            descriptor_generation: message.descriptor_generation,
            modes,
            max_keepalive_ms: message.max_keepalive_ms,
            endpoint: get_text(&message.endpoint, "endpoint")?,
            mono_ns: message.mono_ns,
        };
        offer.check()?;
        Ok(offer)
    }
}

const _: () = assert!(ENDPOINT_LEN > MAX_ENDPOINT_BYTES);

/// Encode the daemon's authority as a control sample.
///
/// # Errors
///
/// [`LaneError::Invalid`] for a grant whose token is zero or whose holder
/// does not fit [`HOLDER_LEN`].
pub fn control_to_wire(
    authority: &Authority,
    seq: u64,
    period_ms: u32,
) -> Result<wire::Control, LaneError> {
    let mut message = wire::Control::zeroed();
    message.schema_version = SCHEMA_VERSION;
    message.instance_id = authority.daemon_instance_id;
    message.seq = seq;
    message.mono_ns = monotonic_ns();
    message.generation = authority.generation;
    message.stop_generation = authority.stop_generation;
    message.period_ms = period_ms;
    if authority.kill_latched {
        message.flags |= CONTROL_KILL_LATCHED;
    }
    if let Some(grant) = &authority.grant {
        if grant.lane_token == 0 {
            return invalid("a grant's lane_token is zero");
        }
        message.flags |= CONTROL_GRANTED;
        message.lane_token = grant.lane_token;
        message.target_instance_id = grant.target_instance_id;
        message.mode = grant.mode.code();
        put_text(&mut message.holder, &grant.holder, "holder")?;
    }
    Ok(message)
}

/// Decode a control sample.
///
/// # Errors
///
/// [`LaneError::Invalid`] naming the first defect: another schema version,
/// an unknown flag, a grant without a token, a mode or an instance, or
/// grant fields set without a grant.
pub fn authority_from_wire(message: &wire::Control) -> Result<Authority, LaneError> {
    if message.schema_version != SCHEMA_VERSION {
        return invalid(format!(
            "control schema_version {} is not {SCHEMA_VERSION}",
            message.schema_version
        ));
    }
    if message.flags & !CONTROL_FLAGS_ALL != 0 {
        return invalid(format!(
            "control flags {:#x} set an unknown bit",
            message.flags
        ));
    }
    if message.instance_id == 0 {
        return invalid("control instance_id is zero");
    }
    let holder = get_text(&message.holder, "holder")?;
    let grant = if message.flags & CONTROL_GRANTED == 0 {
        if message.lane_token != 0
            || message.target_instance_id != 0
            || message.mode != 0
            || !holder.is_empty()
        {
            return invalid("control names grant fields without the granted flag");
        }
        None
    } else {
        let Some(mode) = Mode::from_code(message.mode) else {
            return invalid(format!("control mode {} is unknown", message.mode));
        };
        if message.lane_token == 0 || message.target_instance_id == 0 {
            return invalid("a granted control has a zero lane_token or target_instance_id");
        }
        Some(Grant {
            lane_token: message.lane_token,
            target_instance_id: message.target_instance_id,
            mode,
            holder,
        })
    };
    Ok(Authority {
        daemon_instance_id: message.instance_id,
        generation: message.generation,
        kill_latched: message.flags & CONTROL_KILL_LATCHED != 0,
        grant,
        stop_generation: message.stop_generation,
    })
}

const _: () = assert!(HOLDER_LEN == 64);

/// One echo, decoded.
#[derive(Debug, Clone, PartialEq)]
pub struct EchoRecord {
    /// The provider instance that reached the verdict (0 before encoding).
    pub instance_id: u64,
    /// The verdict.
    pub verdict: Verdict,
    /// When it was reached, `CLOCK_MONOTONIC` nanoseconds.
    pub mono_ns: u64,
    /// The command's grant generation.
    pub generation: u64,
    /// The command's writer instance.
    pub sender_instance_id: u64,
    /// The command's seq.
    pub sender_seq: u64,
    /// The command's `timestamp_us`.
    pub timestamp_us: u64,
    /// The delivered targets (accepted, lapsed), empty otherwise.
    pub targets: Vec<f64>,
}

impl EchoRecord {
    /// The echo of one gate event, stamped now.
    #[must_use]
    pub fn of(event: &Event) -> Self {
        let (command, verdict, targets): (Option<&Command>, Verdict, Vec<f64>) = match event {
            Event::Deliver(command) => {
                (Some(command), Verdict::Accepted, command.targets().to_vec())
            }
            Event::Refused(command, verdict, _) => (command.as_ref(), *verdict, Vec::new()),
            Event::Lapsed(command) => (Some(command), Verdict::Lapsed, command.targets().to_vec()),
        };
        Self {
            instance_id: 0,
            verdict,
            mono_ns: monotonic_ns(),
            generation: command.map_or(0, |command| command.generation),
            sender_instance_id: command.map_or(0, |command| command.sender_instance_id),
            sender_seq: command.map_or(0, |command| command.seq),
            timestamp_us: command.map_or(0, |command| command.timestamp_us),
            targets,
        }
    }

    /// The echo as published.
    #[must_use]
    pub fn to_wire(&self, instance_id: u64, seq: u64) -> wire::Echo {
        let mut message = wire::Echo::zeroed();
        message.schema_version = SCHEMA_VERSION;
        message.verdict = self.verdict.code();
        message.instance_id = instance_id;
        message.seq = seq;
        message.mono_ns = self.mono_ns;
        message.generation = self.generation;
        message.sender_instance_id = self.sender_instance_id;
        message.sender_seq = self.sender_seq;
        message.timestamp_us = self.timestamp_us;
        let count = self.targets.len().min(MAX_JOINTS);
        message.joint_count = u32::try_from(count).unwrap_or(0);
        message.targets[..count].copy_from_slice(&self.targets[..count]);
        message
    }

    /// Decode an echo.
    ///
    /// # Errors
    ///
    /// [`LaneError::Invalid`] for another schema version, an unknown
    /// verdict or a joint count past [`MAX_JOINTS`].
    pub fn from_wire(message: &wire::Echo) -> Result<Self, LaneError> {
        if message.schema_version != SCHEMA_VERSION {
            return invalid(format!(
                "echo schema_version {} is not {SCHEMA_VERSION}",
                message.schema_version
            ));
        }
        let Some(verdict) = Verdict::from_code(message.verdict) else {
            return invalid(format!("echo verdict {} is unknown", message.verdict));
        };
        let count = usize::try_from(message.joint_count).unwrap_or(usize::MAX);
        if count > MAX_JOINTS {
            return invalid(format!(
                "echo joint_count {} exceeds {MAX_JOINTS}",
                message.joint_count
            ));
        }
        Ok(Self {
            instance_id: message.instance_id,
            verdict,
            mono_ns: message.mono_ns,
            generation: message.generation,
            sender_instance_id: message.sender_instance_id,
            sender_seq: message.sender_seq,
            timestamp_us: message.timestamp_us,
            targets: message.targets[..count].to_vec(),
        })
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn offer() -> OfferInfo {
        OfferInfo {
            instance_id: 5,
            descriptor_generation: 1,
            modes: vec![Mode::Joints],
            max_keepalive_ms: 1000,
            endpoint: "/run/d1-ee-lane/a.sock".to_owned(),
            mono_ns: 0,
        }
    }

    #[test]
    fn an_offer_round_trips_and_its_rules_hold() {
        let message = offer().to_wire(1).unwrap();
        let decoded = OfferInfo::from_wire(&message).unwrap();
        assert_eq!(
            decoded,
            OfferInfo {
                mono_ns: message.mono_ns,
                ..offer()
            }
        );
        for broken in [
            OfferInfo {
                endpoint: "relative".to_owned(),
                ..offer()
            },
            OfferInfo {
                max_keepalive_ms: 5000,
                ..offer()
            },
            OfferInfo {
                modes: Vec::new(),
                ..offer()
            },
            OfferInfo {
                instance_id: 0,
                ..offer()
            },
        ] {
            assert!(broken.to_wire(1).is_err(), "{broken:?}");
        }
        let mut message = offer().to_wire(1).unwrap();
        message.modes = 0b10;
        assert!(OfferInfo::from_wire(&message).is_err());
    }

    #[test]
    fn a_control_round_trips_with_and_without_a_grant() {
        let granted = Authority {
            daemon_instance_id: 9,
            generation: 4,
            kill_latched: true,
            grant: Some(Grant {
                lane_token: 77,
                target_instance_id: 5,
                mode: Mode::Joints,
                holder: "teleop-station-server".to_owned(),
            }),
            stop_generation: 2,
        };
        let message = control_to_wire(&granted, 1, 100).unwrap();
        assert_eq!(message.flags, CONTROL_KILL_LATCHED | CONTROL_GRANTED);
        assert_eq!(authority_from_wire(&message).unwrap(), granted);
        let free = Authority {
            grant: None,
            kill_latched: false,
            ..granted.clone()
        };
        let message = control_to_wire(&free, 2, 100).unwrap();
        assert_eq!(message.flags, 0);
        assert_eq!(authority_from_wire(&message).unwrap(), free);
        let mut broken = message;
        broken.lane_token = 1;
        assert!(authority_from_wire(&broken).is_err());
        let mut broken = message;
        broken.flags = 1 << 2;
        assert!(authority_from_wire(&broken).is_err());
        let mut broken = control_to_wire(&granted, 3, 100).unwrap();
        broken.lane_token = 0;
        assert!(authority_from_wire(&broken).is_err());
    }

    #[test]
    fn an_echo_round_trips() {
        let command = Command::joints(3, 4, 5, 6, 7, 8, 200, &[0.25, 0.5]);
        let record = EchoRecord::of(&Event::Deliver(command));
        let decoded = EchoRecord::from_wire(&record.to_wire(11, 1)).unwrap();
        assert_eq!(decoded.instance_id, 11);
        assert_eq!(decoded.verdict, Verdict::Accepted);
        assert_eq!(decoded.targets, vec![0.25, 0.5]);
        assert_eq!(decoded.sender_seq, 4);
        let refused = EchoRecord::of(&Event::Refused(None, Verdict::Malformed, None));
        let decoded = EchoRecord::from_wire(&refused.to_wire(11, 2)).unwrap();
        assert_eq!(decoded.verdict, Verdict::Malformed);
        assert!(decoded.targets.is_empty());
    }
}
