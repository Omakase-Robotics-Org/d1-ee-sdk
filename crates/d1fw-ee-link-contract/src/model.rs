//! The owned form of a link report, its strict decode, and the receiver's
//! checks of a sample in order and of a proof.
//!
//! A provider returns a [`LinkReport`]: what only it knows (the bus, its
//! identity, the device counter). The runtime adds the instance, the
//! sequence number, the publish time and the declaration epoch, making a
//! [`Sample`], and encodes it with [`Sample::to_wire`], which refuses what
//! the receiver would refuse.
//!
//! The receiver applies three layers, in this order:
//!
//! 1. [`Sample::from_wire`] — the rules one sample can be judged by alone.
//! 2. [`check_received`] — the rules against the descriptor it accepted,
//!    the previous sample and its own clock at receipt.
//! 3. [`is_proof`] — whether the sample shows a live device.
//!
//! A violation of 1 or 2 clears the side's presence at once
//! (`spec/end_effector_link.shm/1.md` §5).

use std::{fmt, str::FromStr};

use crate::{
    CLOCK_TOLERANCE_MS, DRIVER_LEN, MAX_READING_AGE_MS, MODEL_LEN, PROTOCOL_LEN, PROVIDER_LEN,
    SCHEMA_VERSION, SIM_PROTOCOL, TRANSPORT_LEN, VERSION_LEN,
    wire::{self, FLAGS_ALL, LINK_SIMULATED},
};

/// Why a report could not be built or exchanged.
#[derive(Debug, Clone, PartialEq, Eq, thiserror::Error)]
pub enum LinkError {
    /// A field is out of its range or malformed.
    #[error("{0}")]
    Invalid(String),
    /// iceoryx2 failed (a service, a port, a send).
    #[error("{0}")]
    Transport(String),
}

/// The bus a direct-link provider opened: the manifest's `models[].links`
/// vocabulary without `flange`, which is the daemon's relay and never a
/// direct link.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum Transport {
    /// Classic CAN on an interface of the robot's computer.
    Can,
    /// CAN FD on an interface of the robot's computer.
    Canfd,
    /// A USB serial adapter (RS-485, RS-232, TTL).
    UsbSerial,
    /// Ethernet (UDP, TCP or a raw protocol over it).
    Ethernet,
}

impl Transport {
    /// Every transport, in vocabulary order.
    pub const ALL: [Self; 4] = [Self::Can, Self::Canfd, Self::UsbSerial, Self::Ethernet];

    /// The token, as the manifest and the report spell it.
    #[must_use]
    pub const fn as_str(self) -> &'static str {
        match self {
            Self::Can => "can",
            Self::Canfd => "canfd",
            Self::UsbSerial => "usb-serial",
            Self::Ethernet => "ethernet",
        }
    }
}

impl fmt::Display for Transport {
    fn fmt(&self, formatter: &mut fmt::Formatter<'_>) -> fmt::Result {
        formatter.write_str(self.as_str())
    }
}

impl FromStr for Transport {
    type Err = LinkError;

    fn from_str(token: &str) -> Result<Self, LinkError> {
        Self::ALL
            .into_iter()
            .find(|transport| transport.as_str() == token)
            .ok_or_else(|| {
                LinkError::Invalid(if token == "flange" {
                    "transport flange is the daemon's relay, never a direct link".to_owned()
                } else {
                    format!(
                        "transport {token:?} is none of {}",
                        Self::ALL.map(Self::as_str).join(", ")
                    )
                })
            })
    }
}

/// What a provider reports of its link: the part of a report only it
/// knows.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct LinkReport {
    /// The bus the provider opened.
    pub transport: Transport,
    /// A display token for the wire protocol on that bus; not compared by
    /// the daemon. [`SIM_PROTOCOL`] requires `simulated`.
    pub protocol: String,
    /// The provider id: the manifest's `id`.
    pub provider: String,
    /// The provider release: the manifest's `version`.
    pub version: String,
    /// The descriptor's `driver`.
    pub driver: String,
    /// The descriptor's `model`.
    pub model: String,
    /// Device frames counted since the provider started: one per frame
    /// received from the device over `transport`, decoded, and newer than
    /// the previous counted frame by the device's own sequence or
    /// timestamp. It never advances on a timer, a republish, a retry, a
    /// local echo or any other source, unless `simulated`.
    pub readings: u64,
    /// `CLOCK_MONOTONIC` nanoseconds at receipt of the newest counted frame;
    /// `0` before the first.
    pub last_reading_mono_ns: u64,
    /// The readings come from a simulated source ([`LINK_SIMULATED`]).
    pub simulated: bool,
}

/// A whole report: the provider's part and what the runtime stamps on it.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct Sample {
    /// The provider instance.
    pub instance_id: u64,
    /// Per instance, strictly increasing from 1.
    pub seq: u64,
    /// `CLOCK_MONOTONIC` nanoseconds at publish.
    pub mono_ns: u64,
    /// The declaration epoch the provider's part was produced in.
    pub descriptor_generation: u64,
    /// The provider's part.
    pub report: LinkReport,
}

/// The descriptor a receiver accepted for the side: the only instance and
/// generation a sample may carry.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Accepted {
    /// The accepted descriptor's instance.
    pub instance_id: u64,
    /// The accepted descriptor's generation.
    pub descriptor_generation: u64,
}

/// Why a receiver refuses a sample. Each refusal clears the side's presence.
#[derive(Debug, Clone, PartialEq, Eq)]
#[non_exhaustive]
pub enum Violation {
    /// `schema_version` is not [`SCHEMA_VERSION`].
    SchemaVersion(u32),
    /// A flag bit schema 1 does not define is set.
    UnknownFlags(u32),
    /// A `reserved` word is not zero.
    Reserved,
    /// A text field is empty, is not UTF-8, or has a non-NUL byte after its
    /// first NUL.
    Text {
        /// The field.
        field: &'static str,
        /// What is wrong with it.
        why: &'static str,
    },
    /// `transport` is outside the vocabulary, or is `flange`.
    Transport(String),
    /// `protocol` is [`SIM_PROTOCOL`] without [`LINK_SIMULATED`].
    SimWithoutFlag,
    /// `last_reading_mono_ns` is later than `mono_ns`.
    ReadingAfterPublish {
        /// The reading's receipt time.
        last_reading_mono_ns: u64,
        /// The publish time.
        mono_ns: u64,
    },
    /// The sample's instance is not the accepted descriptor's.
    Instance {
        /// The sample's.
        got: u64,
        /// The accepted descriptor's.
        accepted: u64,
    },
    /// The sample's generation is not the accepted descriptor's.
    Generation {
        /// The sample's.
        got: u64,
        /// The accepted descriptor's.
        accepted: u64,
    },
    /// `seq` is 0; the sequence starts at 1.
    SeqZero,
    /// `seq` is not greater than the previous sample's.
    Seq {
        /// The sample's.
        got: u64,
        /// The previous sample's.
        previous: u64,
    },
    /// `readings` is lower than the previous sample's.
    ReadingsWentBack {
        /// The sample's.
        got: u64,
        /// The previous sample's.
        previous: u64,
    },
    /// A stamp lies more than [`CLOCK_TOLERANCE_MS`] after the receiver's
    /// clock at receipt.
    Future {
        /// The field.
        field: &'static str,
        /// Its value.
        value: u64,
        /// The receiver's clock at receipt.
        receipt_mono_ns: u64,
    },
}

impl fmt::Display for Violation {
    fn fmt(&self, formatter: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::SchemaVersion(got) => {
                write!(
                    formatter,
                    "schema_version {got} is not the contract's {SCHEMA_VERSION}"
                )
            }
            Self::UnknownFlags(flags) => {
                write!(
                    formatter,
                    "flags {flags:#x} set a bit schema 1 does not define"
                )
            }
            Self::Reserved => formatter.write_str("a reserved word is not zero"),
            Self::Text { field, why } => write!(formatter, "{field} {why}"),
            Self::Transport(token) => write!(formatter, "transport {token:?}: not a direct link"),
            Self::SimWithoutFlag => {
                write!(
                    formatter,
                    "protocol {SIM_PROTOCOL:?} without LINK_SIMULATED"
                )
            }
            Self::ReadingAfterPublish {
                last_reading_mono_ns,
                mono_ns,
            } => write!(
                formatter,
                "last_reading_mono_ns {last_reading_mono_ns} is after mono_ns {mono_ns}"
            ),
            Self::Instance { got, accepted } => write!(
                formatter,
                "instance_id {got} is not the accepted descriptor's {accepted}"
            ),
            Self::Generation { got, accepted } => write!(
                formatter,
                "descriptor_generation {got} is not the accepted descriptor's {accepted}"
            ),
            Self::SeqZero => write!(formatter, "seq 0: the sequence starts at 1"),
            Self::Seq { got, previous } => {
                write!(
                    formatter,
                    "seq {got} does not follow the previous {previous}"
                )
            }
            Self::ReadingsWentBack { got, previous } => {
                write!(formatter, "readings {got} is below the previous {previous}")
            }
            Self::Future {
                field,
                value,
                receipt_mono_ns,
            } => write!(
                formatter,
                "{field} {value} is later than the receiver's clock {receipt_mono_ns} at receipt"
            ),
        }
    }
}

impl std::error::Error for Violation {}

fn text(field: &'static str, bytes: &[u8]) -> Result<String, Violation> {
    let end = bytes
        .iter()
        .position(|&byte| byte == 0)
        .unwrap_or(bytes.len());
    if end == 0 {
        return Err(Violation::Text {
            field,
            why: "is empty",
        });
    }
    if bytes[end..].iter().any(|&byte| byte != 0) {
        return Err(Violation::Text {
            field,
            why: "has a byte other than NUL after its end",
        });
    }
    std::str::from_utf8(&bytes[..end])
        .map(str::to_owned)
        .map_err(|_| Violation::Text {
            field,
            why: "is not UTF-8",
        })
}

fn put<const N: usize>(field: &str, value: &str) -> Result<[u8; N], LinkError> {
    if value.is_empty() || value.len() > N || value.contains('\0') {
        return Err(LinkError::Invalid(format!(
            "{field} {value:?} must be 1 to {N} bytes without NUL"
        )));
    }
    let mut bytes = [0_u8; N];
    bytes[..value.len()].copy_from_slice(value.as_bytes());
    Ok(bytes)
}

impl Sample {
    /// The wire form.
    ///
    /// # Errors
    ///
    /// [`LinkError::Invalid`] for a text longer than its capacity, empty or
    /// containing NUL, and for any report [`Sample::from_wire`] would
    /// refuse (`protocol` [`SIM_PROTOCOL`] without `simulated`, a newest
    /// reading after `mono_ns`).
    pub fn to_wire(&self) -> Result<wire::Report, LinkError> {
        let report = &self.report;
        let message = wire::Report {
            schema_version: SCHEMA_VERSION,
            flags: if report.simulated { LINK_SIMULATED } else { 0 },
            instance_id: self.instance_id,
            seq: self.seq,
            mono_ns: self.mono_ns,
            descriptor_generation: self.descriptor_generation,
            readings: report.readings,
            last_reading_mono_ns: report.last_reading_mono_ns,
            reserved: [0; crate::RESERVED_WORDS],
            transport: put::<TRANSPORT_LEN>("transport", report.transport.as_str())?,
            protocol: put::<PROTOCOL_LEN>("protocol", &report.protocol)?,
            provider: put::<PROVIDER_LEN>("provider", &report.provider)?,
            version: put::<VERSION_LEN>("version", &report.version)?,
            driver: put::<DRIVER_LEN>("driver", &report.driver)?,
            model: put::<MODEL_LEN>("model", &report.model)?,
        };
        Self::from_wire(&message).map_err(|violation| LinkError::Invalid(violation.to_string()))?;
        Ok(message)
    }

    /// Decode one sample by the rules it can be judged by alone.
    ///
    /// # Errors
    ///
    /// The first [`Violation`] found: `schema_version`, an undefined flag
    /// bit, a non-zero reserved word, a malformed or empty text, a
    /// `transport` outside the vocabulary or `flange`, [`SIM_PROTOCOL`]
    /// without [`LINK_SIMULATED`], and `last_reading_mono_ns` after
    /// `mono_ns`.
    pub fn from_wire(message: &wire::Report) -> Result<Self, Violation> {
        if message.schema_version != SCHEMA_VERSION {
            return Err(Violation::SchemaVersion(message.schema_version));
        }
        if message.flags & !FLAGS_ALL != 0 {
            return Err(Violation::UnknownFlags(message.flags));
        }
        if message.reserved.iter().any(|&word| word != 0) {
            return Err(Violation::Reserved);
        }
        let token = text("transport", &message.transport)?;
        let transport = token
            .parse::<Transport>()
            .map_err(|_| Violation::Transport(token))?;
        let protocol = text("protocol", &message.protocol)?;
        let provider = text("provider", &message.provider)?;
        let version = text("version", &message.version)?;
        let driver = text("driver", &message.driver)?;
        let model = text("model", &message.model)?;
        let simulated = message.flags & LINK_SIMULATED != 0;
        if protocol == SIM_PROTOCOL && !simulated {
            return Err(Violation::SimWithoutFlag);
        }
        if message.last_reading_mono_ns > message.mono_ns {
            return Err(Violation::ReadingAfterPublish {
                last_reading_mono_ns: message.last_reading_mono_ns,
                mono_ns: message.mono_ns,
            });
        }
        Ok(Self {
            instance_id: message.instance_id,
            seq: message.seq,
            mono_ns: message.mono_ns,
            descriptor_generation: message.descriptor_generation,
            report: LinkReport {
                transport,
                protocol,
                provider,
                version,
                driver,
                model,
                readings: message.readings,
                last_reading_mono_ns: message.last_reading_mono_ns,
                simulated,
            },
        })
    }
}

/// Check a decoded sample against the accepted descriptor, the previous
/// sample of the same instance and generation (`None` for the first since
/// the side was last cleared), and the receiver's `CLOCK_MONOTONIC` at
/// receipt.
///
/// # Errors
///
/// The first [`Violation`] found: another instance or generation, `seq` 0
/// or not above the previous one, `readings` below the previous one, `mono_ns` or
/// `last_reading_mono_ns` later than `receipt_mono_ns` plus
/// [`CLOCK_TOLERANCE_MS`].
pub fn check_received(
    sample: &Sample,
    previous: Option<&Sample>,
    accepted: Accepted,
    receipt_mono_ns: u64,
) -> Result<(), Violation> {
    if sample.instance_id != accepted.instance_id {
        return Err(Violation::Instance {
            got: sample.instance_id,
            accepted: accepted.instance_id,
        });
    }
    if sample.descriptor_generation != accepted.descriptor_generation {
        return Err(Violation::Generation {
            got: sample.descriptor_generation,
            accepted: accepted.descriptor_generation,
        });
    }
    if sample.seq == 0 {
        return Err(Violation::SeqZero);
    }
    if let Some(previous) = previous {
        if sample.seq <= previous.seq {
            return Err(Violation::Seq {
                got: sample.seq,
                previous: previous.seq,
            });
        }
        if sample.report.readings < previous.report.readings {
            return Err(Violation::ReadingsWentBack {
                got: sample.report.readings,
                previous: previous.report.readings,
            });
        }
    }
    let latest = receipt_mono_ns.saturating_add(CLOCK_TOLERANCE_MS * 1_000_000);
    // The reading first: a decoded sample's reading is never after its
    // publish time, so with `mono_ns` first this arm could never fire.
    for (field, value) in [
        ("last_reading_mono_ns", sample.report.last_reading_mono_ns),
        ("mono_ns", sample.mono_ns),
    ] {
        if value > latest {
            return Err(Violation::Future {
                field,
                value,
                receipt_mono_ns,
            });
        }
    }
    Ok(())
}

/// Whether a sample that passed [`check_received`] is a proof of a live
/// device: its `readings` and `last_reading_mono_ns` exceed those of the
/// previous proof (`None`: none yet, both compared with zero), its newest
/// reading is at most [`MAX_READING_AGE_MS`] old at receipt, it is not
/// simulated unless the receiver runs a simulated backend, and its `seq` is
/// not 0.
#[must_use]
pub fn is_proof(
    sample: &Sample,
    previous_proof: Option<&Sample>,
    receipt_mono_ns: u64,
    simulated_backend: bool,
) -> bool {
    let report = &sample.report;
    let (readings, last_reading) = previous_proof.map_or((0, 0), |proof| {
        (proof.report.readings, proof.report.last_reading_mono_ns)
    });
    sample.seq != 0
        && (simulated_backend || !report.simulated)
        && report.readings > readings
        && report.last_reading_mono_ns > last_reading
        && receipt_mono_ns.saturating_sub(report.last_reading_mono_ns)
            <= MAX_READING_AGE_MS * 1_000_000
}

#[cfg(test)]
mod tests {
    use super::*;

    const MS: u64 = 1_000_000;

    fn sample() -> Sample {
        Sample {
            instance_id: 41,
            seq: 7,
            mono_ns: 10_000 * MS,
            descriptor_generation: 1,
            report: LinkReport {
                transport: Transport::Ethernet,
                protocol: "udp".to_owned(),
                provider: "omakase.wuji".to_owned(),
                version: "0.2.0".to_owned(),
                driver: "wuji-hand2".to_owned(),
                model: "wuji/wujihand2".to_owned(),
                readings: 100,
                last_reading_mono_ns: 9_995 * MS,
                simulated: false,
            },
        }
    }

    fn refused(edit: impl FnOnce(&mut wire::Report)) -> Violation {
        let mut message = sample().to_wire().unwrap();
        edit(&mut message);
        Sample::from_wire(&message).expect_err("refused")
    }

    #[test]
    fn a_report_round_trips() {
        let sample = sample();
        assert_eq!(
            Sample::from_wire(&sample.to_wire().unwrap()).unwrap(),
            sample
        );
        let mut simulated = sample;
        simulated.report.simulated = true;
        simulated.report.protocol = SIM_PROTOCOL.to_owned();
        let message = simulated.to_wire().unwrap();
        assert_eq!(message.flags, LINK_SIMULATED);
        assert_eq!(Sample::from_wire(&message).unwrap(), simulated);
    }

    #[test]
    fn every_transport_token_parses_back_and_flange_is_refused() {
        for transport in Transport::ALL {
            assert_eq!(transport.as_str().parse::<Transport>().unwrap(), transport);
        }
        assert!("flange".parse::<Transport>().is_err());
        assert!("rs485".parse::<Transport>().is_err());
    }

    #[test]
    fn another_schema_version_is_refused() {
        assert_eq!(
            refused(|message| message.schema_version = 2),
            Violation::SchemaVersion(2)
        );
    }

    #[test]
    fn an_undefined_flag_is_refused() {
        assert_eq!(
            refused(|message| message.flags = 1 << 1),
            Violation::UnknownFlags(2)
        );
    }

    #[test]
    fn a_reserved_word_set_is_refused() {
        for word in 0..crate::RESERVED_WORDS {
            assert_eq!(
                refused(|message| message.reserved[word] = 1),
                Violation::Reserved
            );
        }
    }

    #[test]
    fn malformed_text_is_refused_in_every_field() {
        type Field = fn(&mut wire::Report) -> &mut [u8];
        let fields: [(&str, Field); 6] = [
            ("transport", |message| &mut message.transport),
            ("protocol", |message| &mut message.protocol),
            ("provider", |message| &mut message.provider),
            ("version", |message| &mut message.version),
            ("driver", |message| &mut message.driver),
            ("model", |message| &mut message.model),
        ];
        for (name, field) in fields {
            let empty = refused(|message| field(message).fill(0));
            assert_eq!(
                empty,
                Violation::Text {
                    field: name,
                    why: "is empty"
                }
            );
            let after_end = refused(|message| {
                let bytes = field(message);
                let last = bytes.len() - 1;
                bytes[last] = b'x';
            });
            assert!(
                matches!(after_end, Violation::Text { field, why } if field == name && why.contains("after its end")),
                "{name}: {after_end}"
            );
            let not_utf8 = refused(|message| field(message)[0] = 0xff);
            assert!(
                matches!(not_utf8, Violation::Text { field, why: "is not UTF-8" } if field == name),
                "{name}: {not_utf8}"
            );
        }
    }

    #[test]
    fn a_transport_outside_the_vocabulary_or_flange_is_refused() {
        for token in ["flange", "rs485", "usb"] {
            let violation = refused(|message| {
                message.transport = [0; TRANSPORT_LEN];
                message.transport[..token.len()].copy_from_slice(token.as_bytes());
            });
            assert_eq!(violation, Violation::Transport(token.to_owned()));
        }
    }

    #[test]
    fn protocol_sim_without_the_flag_is_refused() {
        assert_eq!(
            refused(|message| {
                message.protocol = [0; PROTOCOL_LEN];
                message.protocol[..3].copy_from_slice(b"sim");
            }),
            Violation::SimWithoutFlag
        );
        let mut sample = sample();
        sample.report.protocol = SIM_PROTOCOL.to_owned();
        assert!(sample.to_wire().is_err(), "the encoder refuses it too");
    }

    #[test]
    fn a_reading_after_the_publish_time_is_refused() {
        let violation = refused(|message| message.last_reading_mono_ns = message.mono_ns + 1);
        assert!(matches!(violation, Violation::ReadingAfterPublish { .. }));
    }

    #[test]
    fn the_encoder_refuses_text_over_capacity() {
        let mut sample = sample();
        sample.report.model = "m".repeat(MODEL_LEN + 1);
        assert!(sample.to_wire().is_err());
        sample.report.model = "m".repeat(MODEL_LEN);
        let full = sample.to_wire().unwrap();
        assert_eq!(
            Sample::from_wire(&full).unwrap().report.model.len(),
            MODEL_LEN
        );
        sample.report.model = "a\0b".to_owned();
        assert!(sample.to_wire().is_err());
    }

    fn accepted() -> Accepted {
        Accepted {
            instance_id: 41,
            descriptor_generation: 1,
        }
    }

    #[test]
    fn a_sample_of_another_instance_or_generation_is_refused() {
        let receipt = 10_001 * MS;
        let mut other = sample();
        other.instance_id = 42;
        assert!(matches!(
            check_received(&other, None, accepted(), receipt),
            Err(Violation::Instance { got: 42, .. })
        ));
        let mut other = sample();
        other.descriptor_generation = 2;
        assert!(matches!(
            check_received(&other, None, accepted(), receipt),
            Err(Violation::Generation { got: 2, .. })
        ));
    }

    #[test]
    fn seq_must_rise_and_readings_must_not_fall() {
        let receipt = 10_001 * MS;
        let previous = sample();
        let mut same_seq = sample();
        same_seq.report.readings += 1;
        assert!(matches!(
            check_received(&same_seq, Some(&previous), accepted(), receipt),
            Err(Violation::Seq {
                got: 7,
                previous: 7
            })
        ));
        let mut fell = sample();
        fell.seq += 1;
        fell.report.readings -= 1;
        assert!(matches!(
            check_received(&fell, Some(&previous), accepted(), receipt),
            Err(Violation::ReadingsWentBack {
                got: 99,
                previous: 100
            })
        ));
        let mut frozen = sample();
        frozen.seq += 1;
        assert_eq!(
            check_received(&frozen, Some(&previous), accepted(), receipt),
            Ok(())
        );
    }

    #[test]
    fn a_stamp_after_the_receipt_clock_is_refused_beyond_one_ms() {
        let sample = sample();
        let tolerated = sample.mono_ns - CLOCK_TOLERANCE_MS * MS;
        assert_eq!(check_received(&sample, None, accepted(), tolerated), Ok(()));
        assert!(matches!(
            check_received(&sample, None, accepted(), tolerated - 1),
            Err(Violation::Future {
                field: "mono_ns",
                ..
            })
        ));
    }

    #[test]
    fn a_future_last_reading_is_refused_by_its_own_field() {
        let mut sample = sample();
        let receipt = 9_000 * MS;
        sample.report.last_reading_mono_ns = receipt + CLOCK_TOLERANCE_MS * MS + 1;
        assert!(sample.mono_ns >= sample.report.last_reading_mono_ns);
        assert!(matches!(
            check_received(&sample, None, accepted(), receipt),
            Err(Violation::Future {
                field: "last_reading_mono_ns",
                ..
            })
        ));
    }

    #[test]
    fn a_first_sample_with_seq_zero_is_neither_accepted_nor_a_proof() {
        let mut zero = sample();
        zero.seq = 0;
        let receipt = 10_001 * MS;
        assert_eq!(
            check_received(&zero, None, accepted(), receipt),
            Err(Violation::SeqZero)
        );
        assert!(!is_proof(&zero, None, receipt, false));
        let mut one = zero;
        one.seq = 1;
        assert_eq!(check_received(&one, None, accepted(), receipt), Ok(()));
        assert!(is_proof(&one, None, receipt, false));
    }

    #[test]
    fn a_proof_needs_an_advanced_counter_a_fresh_reading_and_no_simulation() {
        let first = sample();
        let receipt = first.mono_ns;
        assert!(is_proof(&first, None, receipt, false));
        let mut next = sample();
        next.seq += 1;
        next.report.readings += 1;
        next.report.last_reading_mono_ns += 20 * MS;
        next.mono_ns += 20 * MS;
        assert!(is_proof(&next, Some(&first), next.mono_ns, false));

        let mut frozen = next.clone();
        frozen.report.readings = first.report.readings;
        assert!(!is_proof(&frozen, Some(&first), next.mono_ns, false));
        let mut same_time = next.clone();
        same_time.report.last_reading_mono_ns = first.report.last_reading_mono_ns;
        assert!(!is_proof(&same_time, Some(&first), next.mono_ns, false));

        let age_limit = next.report.last_reading_mono_ns + MAX_READING_AGE_MS * MS;
        assert!(is_proof(&next, Some(&first), age_limit, false));
        assert!(!is_proof(&next, Some(&first), age_limit + 1, false));

        let mut simulated = next.clone();
        simulated.report.simulated = true;
        assert!(!is_proof(&simulated, Some(&first), next.mono_ns, false));
        assert!(is_proof(&simulated, Some(&first), next.mono_ns, true));

        let mut never_read = sample();
        never_read.report.readings = 0;
        never_read.report.last_reading_mono_ns = 0;
        assert!(!is_proof(&never_read, None, never_read.mono_ns, false));
    }
}
