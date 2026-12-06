//! The machine-readable layout of `end_effector_lane.shm/1`.
//!
//! [`document`] describes the datagram, the three messages, their codes, the
//! services' iceoryx2 settings and the timing rules, as computed from this
//! crate's own definitions. The committed
//! `spec/end_effector_lane.shm/1.layout.json` must equal it, and its SHA-256
//! is pinned in [`LANE_LAYOUT_SHA256`].

use serde_json::{Value, json};

use crate::{
    CONTRACT, CONTROL_ABSENT_MS, CONTROL_PERIOD_MS, DEFAULT_ENDPOINT_DIR, DEFAULT_MAX_KEEPALIVE_MS,
    DEFAULT_SOCKET_MODE, ENDPOINT_LEN, FUTURE_TOLERANCE_MS, HOLDER_LEN, ICEORYX2_VERSION,
    MAX_AGE_MS, MAX_ENDPOINT_BYTES, MAX_JOINTS, MAX_KEEPALIVE_MS, MIN_KEEPALIVE_MS, Mode,
    OFFER_PERIOD_MS, OFFER_STALE_MS, SCHEMA_VERSION,
    frame::{self, COMMAND_LEN},
    gate::Verdict,
    names,
    ports::{ECHO_TOPIC, LATCHED_TOPIC, TopicSpec},
    wire,
};

/// The repository-relative path of the committed layout.
pub const COMMITTED_PATH: &str = "spec/end_effector_lane.shm/1.layout.json";

/// The SHA-256 of the committed layout file.
///
/// Version 1 of the contract is frozen once released: a change to the
/// datagram, a message, a code or a service setting is version 2, in its own
/// `2.layout.json`.
pub const LANE_LAYOUT_SHA256: &str =
    "1eb7477e342c641ff1b02058cabbcef250bd8d4ef6529cd99768ac6aff9e442a";

fn field_size<T, F>(_: fn(&T) -> &F) -> usize {
    core::mem::size_of::<F>()
}

macro_rules! message {
    ($module:ident :: $ty:ident, $type_name:expr, { $($field:ident : $kind:expr),* $(,)? }) => {{
        let fields: Vec<Value> = vec![$(
            json!({
                "name": stringify!($field),
                "offset": core::mem::offset_of!($module::$ty, $field),
                "size": field_size(|message: &$module::$ty| &message.$field),
                "type": $kind,
            })
        ),*];
        json!({
            "name": stringify!($ty),
            "type_name": $type_name,
            "size": core::mem::size_of::<$module::$ty>(),
            "align": core::mem::align_of::<$module::$ty>(),
            "fields": fields,
        })
    }};
}

/// The datagram and every message.
#[must_use]
pub fn messages() -> Vec<Value> {
    vec![
        message!(frame::Command, "datagram", {
            schema_version: "u32",
            mode: "u32",
            sender_instance_id: "u64",
            seq: "u64",
            mono_ns: "u64",
            generation: "u64",
            lane_token: "u64",
            timestamp_us: "u64",
            keepalive_ms: "u32",
            joint_count: "u32",
            targets: format!("f64[{MAX_JOINTS}]"),
        }),
        message!(wire::Offer, wire::type_name::<wire::Offer>(), {
            schema_version: "u32",
            modes: "u32",
            instance_id: "u64",
            seq: "u64",
            mono_ns: "u64",
            descriptor_generation: "u64",
            max_keepalive_ms: "u32",
            reserved: "u32",
            endpoint: format!("u8[{ENDPOINT_LEN}]"),
        }),
        message!(wire::Control, wire::type_name::<wire::Control>(), {
            schema_version: "u32",
            flags: "u32",
            instance_id: "u64",
            seq: "u64",
            mono_ns: "u64",
            generation: "u64",
            lane_token: "u64",
            stop_generation: "u64",
            target_instance_id: "u64",
            mode: "u32",
            period_ms: "u32",
            holder: format!("u8[{HOLDER_LEN}]"),
        }),
        message!(wire::Echo, wire::type_name::<wire::Echo>(), {
            schema_version: "u32",
            verdict: "u32",
            instance_id: "u64",
            seq: "u64",
            mono_ns: "u64",
            generation: "u64",
            sender_instance_id: "u64",
            sender_seq: "u64",
            timestamp_us: "u64",
            joint_count: "u32",
            reserved: "u32",
            targets: format!("f64[{MAX_JOINTS}]"),
        }),
    ]
}

fn topic(suffix: &str, payload: &str, publisher: &str, subscriber: &str, spec: TopicSpec) -> Value {
    json!({
        "suffix": suffix,
        "pattern": "publish_subscribe",
        "payload": payload,
        "publisher": publisher,
        "subscriber": subscriber,
        "history_size": spec.history_size,
        "subscriber_max_buffer_size": spec.buffer_size,
        "enable_safe_overflow": spec.safe_overflow,
        "max_publishers": spec.max_publishers,
        "max_subscribers": spec.max_subscribers,
    })
}

/// The whole layout document.
#[must_use]
pub fn document() -> Value {
    let verdicts: serde_json::Map<String, Value> = Verdict::ALL
        .iter()
        .map(|verdict| (verdict.as_str().to_owned(), json!(verdict.code())))
        .collect();
    json!({
        "contract": CONTRACT,
        "schema_version": SCHEMA_VERSION,
        "iceoryx2": ICEORYX2_VERSION,
        "byte_order": "little",
        "root": "the root and prefix of end_effector.shm/1",
        "default_services": format!("omakase/ee/<side>/{{{},{},{}}}", names::OFFER, names::CONTROL, names::ECHO),
        "datagram": {
            "socket": "AF_UNIX SOCK_DGRAM, bound by the provider at the offer's endpoint",
            "size": COMMAND_LEN,
            "default_dir": DEFAULT_ENDPOINT_DIR,
            "default_mode": format!("{DEFAULT_SOCKET_MODE:o}"),
        },
        "limits": {
            "MAX_JOINTS": MAX_JOINTS,
            "ENDPOINT_LEN": ENDPOINT_LEN,
            "MAX_ENDPOINT_BYTES": MAX_ENDPOINT_BYTES,
            "HOLDER_LEN": HOLDER_LEN,
            "MIN_KEEPALIVE_MS": MIN_KEEPALIVE_MS,
            "MAX_KEEPALIVE_MS": MAX_KEEPALIVE_MS,
            "DEFAULT_MAX_KEEPALIVE_MS": DEFAULT_MAX_KEEPALIVE_MS,
        },
        "timing_ms": {
            "CONTROL_PERIOD_MS": CONTROL_PERIOD_MS,
            "CONTROL_ABSENT_MS": CONTROL_ABSENT_MS,
            "OFFER_PERIOD_MS": OFFER_PERIOD_MS,
            "OFFER_STALE_MS": OFFER_STALE_MS,
            "MAX_AGE_MS": MAX_AGE_MS,
            "FUTURE_TOLERANCE_MS": FUTURE_TOLERANCE_MS,
        },
        "codes": {
            "modes": { Mode::Joints.as_str(): Mode::Joints.code() },
            "CONTROL_KILL_LATCHED": wire::CONTROL_KILL_LATCHED,
            "CONTROL_GRANTED": wire::CONTROL_GRANTED,
            "verdicts": verdicts,
        },
        "messages": messages(),
        "services": [
            topic(names::OFFER, "Offer", "provider", "daemon", LATCHED_TOPIC),
            topic(names::CONTROL, "Control", "daemon", "provider", LATCHED_TOPIC),
            topic(names::ECHO, "Echo", "provider", "daemon, observers", ECHO_TOPIC),
        ],
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    fn spec_path(file: &str) -> std::path::PathBuf {
        std::path::Path::new(env!("CARGO_MANIFEST_DIR"))
            .join("../../spec/end_effector_lane.shm")
            .join(file)
    }

    #[test]
    fn every_message_is_tiled_by_its_fields() {
        for message in messages() {
            let mut next = 0_u64;
            for field in message["fields"].as_array().unwrap() {
                assert_eq!(
                    field["offset"].as_u64().unwrap(),
                    next,
                    "{} field {}",
                    message["name"],
                    field["name"]
                );
                next += field["size"].as_u64().unwrap();
            }
            assert_eq!(
                next,
                message["size"].as_u64().unwrap(),
                "{}",
                message["name"]
            );
            assert_eq!(
                message["size"].as_u64().unwrap() % message["align"].as_u64().unwrap(),
                0
            );
        }
    }

    #[test]
    fn the_contract_text_mirrors_the_layout() {
        let text = std::fs::read_to_string(spec_path("1.md")).expect("read the contract text");
        for message in messages() {
            let heading = format!(
                "#### `{}` — `{}`, {} bytes, align {}",
                message["name"].as_str().unwrap(),
                message["type_name"].as_str().unwrap(),
                message["size"],
                message["align"]
            );
            assert!(text.contains(&heading), "missing: {heading}");
            for field in message["fields"].as_array().unwrap() {
                let row = format!(
                    "| {} | {} | `{}` | `{}` |",
                    field["offset"],
                    field["size"],
                    field["name"].as_str().unwrap(),
                    field["type"].as_str().unwrap()
                );
                assert!(text.contains(&row), "missing row {row}");
            }
        }
        for verdict in Verdict::ALL {
            let row = format!("| {} | `{}` |", verdict.code(), verdict.as_str());
            assert!(text.contains(&row), "missing verdict row {row}");
        }
    }

    #[test]
    fn the_committed_layout_is_the_pinned_version_1() {
        use sha2::{Digest, Sha256};
        let bytes = std::fs::read(spec_path("1.layout.json")).expect("read the committed layout");
        let hex: String = Sha256::digest(&bytes)
            .iter()
            .map(|byte| format!("{byte:02x}"))
            .collect();
        assert_eq!(
            hex, LANE_LAYOUT_SHA256,
            "{COMMITTED_PATH} changed: version 1 is frozen; a layout change is version 2"
        );
    }

    /// Regenerate the committed layout with `D1FW_LANE_WRITE_LAYOUT=1
    /// cargo test -p d1fw-ee-lane layout`.
    #[test]
    fn layout_matches_the_committed_spec() {
        let path = spec_path("1.layout.json");
        let generated = format!(
            "{}\n",
            serde_json::to_string_pretty(&document()).expect("serialize the layout")
        );
        if std::env::var_os("D1FW_LANE_WRITE_LAYOUT").is_some() {
            std::fs::write(&path, &generated).expect("write the layout");
        }
        let committed = std::fs::read_to_string(&path).expect("read the committed layout");
        assert!(
            committed == generated,
            "{COMMITTED_PATH} differs from the definitions; regenerate it with \
             D1FW_LANE_WRITE_LAYOUT=1 cargo test -p d1fw-ee-lane layout"
        );
    }
}
