//! The machine-readable layout of `end_effector_link.shm/1`.
//!
//! [`document`] describes the report, its bit, its text vocabulary, the
//! service's iceoryx2 settings and the timing rules, as computed from this
//! crate's own definitions. The committed
//! `spec/end_effector_link.shm/1.layout.json` must equal it, and its SHA-256
//! is pinned in [`LINK_LAYOUT_SHA256`].

use serde_json::{Value, json};

use crate::{
    ACQUIRE_PROOFS, CLOCK_TOLERANCE_MS, CONTRACT, DRIVER_LEN, GRACE_MS, ICEORYX2_VERSION,
    LINK_PERIOD_MS, MAX_READING_AGE_MS, MODEL_LEN, PROOF_SPACING_MS, PROTOCOL_LEN, PROVIDER_LEN,
    RESERVED_WORDS, SCHEMA_VERSION, SIM_PROTOCOL, TRANSPORT_LEN, VERSION_LEN,
    model::Transport,
    names::LINK,
    ports::{LINK_TOPIC, TopicSpec},
    wire,
};

/// The repository-relative path of the committed layout.
pub const COMMITTED_PATH: &str = "spec/end_effector_link.shm/1.layout.json";

/// The SHA-256 of the committed layout file.
///
/// Version 1 of the contract is frozen once released: a change to the
/// layout, the bit, the vocabulary or the service settings is version 2, in
/// its own `2.layout.json`. The daemon and the SDK pin this hash through
/// this crate, so a change fails a test on each side instead of drifting.
pub const LINK_LAYOUT_SHA256: &str =
    "963bc320f914d5dd6e072844ab52bea511b0ca02cf4cfcfc26fa2d021390cce2";

fn field_size<T, F>(_: fn(&T) -> &F) -> usize {
    core::mem::size_of::<F>()
}

macro_rules! message {
    ($ty:ident { $($field:ident : $kind:expr),* $(,)? }) => {{
        let fields: Vec<Value> = vec![$(
            json!({
                "name": stringify!($field),
                "offset": core::mem::offset_of!(wire::$ty, $field),
                "size": field_size(|message: &wire::$ty| &message.$field),
                "type": $kind,
            })
        ),*];
        json!({
            "name": stringify!($ty),
            "type_name": wire::type_name::<wire::$ty>(),
            "size": core::mem::size_of::<wire::$ty>(),
            "align": core::mem::align_of::<wire::$ty>(),
            "fields": fields,
        })
    }};
}

/// Every message: the report.
#[must_use]
pub fn messages() -> Vec<Value> {
    vec![message!(Report {
        schema_version: "u32",
        flags: "u32",
        instance_id: "u64",
        seq: "u64",
        mono_ns: "u64",
        descriptor_generation: "u64",
        readings: "u64",
        last_reading_mono_ns: "u64",
        reserved: format!("u64[{RESERVED_WORDS}]"),
        transport: format!("u8[{TRANSPORT_LEN}]"),
        protocol: format!("u8[{PROTOCOL_LEN}]"),
        provider: format!("u8[{PROVIDER_LEN}]"),
        version: format!("u8[{VERSION_LEN}]"),
        driver: format!("u8[{DRIVER_LEN}]"),
        model: format!("u8[{MODEL_LEN}]"),
    })]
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
    json!({
        "contract": CONTRACT,
        "schema_version": SCHEMA_VERSION,
        "iceoryx2": ICEORYX2_VERSION,
        "byte_order": "little",
        "root": "the root and prefix of end_effector.shm/1",
        "default_service": format!("omakase/ee/<side>/{LINK}"),
        "limits": {
            "TRANSPORT_LEN": TRANSPORT_LEN,
            "PROTOCOL_LEN": PROTOCOL_LEN,
            "PROVIDER_LEN": PROVIDER_LEN,
            "VERSION_LEN": VERSION_LEN,
            "DRIVER_LEN": DRIVER_LEN,
            "MODEL_LEN": MODEL_LEN,
            "RESERVED_WORDS": RESERVED_WORDS,
        },
        "transports": Transport::ALL.map(Transport::as_str),
        "sim_protocol": SIM_PROTOCOL,
        "timing_ms": {
            "LINK_PERIOD_MS": LINK_PERIOD_MS,
            "MAX_READING_AGE_MS": MAX_READING_AGE_MS,
            "CLOCK_TOLERANCE_MS": CLOCK_TOLERANCE_MS,
            "PROOF_SPACING_MS": PROOF_SPACING_MS,
            "GRACE_MS": GRACE_MS,
        },
        "presence": {
            "ACQUIRE_PROOFS": ACQUIRE_PROOFS,
        },
        "codes": {
            "LINK_SIMULATED": wire::LINK_SIMULATED,
        },
        "messages": messages(),
        "services": [
            topic(LINK, "Report", "provider", "daemon", LINK_TOPIC),
        ],
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    fn spec_path(file: &str) -> std::path::PathBuf {
        std::path::Path::new(env!("CARGO_MANIFEST_DIR"))
            .join("../../spec/end_effector_link.shm")
            .join(file)
    }

    #[test]
    fn the_report_is_tiled_by_its_fields() {
        for message in messages() {
            let mut next = 0_u64;
            for field in message["fields"].as_array().unwrap() {
                assert_eq!(
                    field["offset"].as_u64().unwrap(),
                    next,
                    "{} field {} is not where the previous one ended",
                    message["name"],
                    field["name"]
                );
                next += field["size"].as_u64().unwrap();
            }
            assert_eq!(next, message["size"].as_u64().unwrap());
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
            hex, LINK_LAYOUT_SHA256,
            "{COMMITTED_PATH} changed: version 1 is frozen; a layout change is version 2"
        );
    }

    /// Regenerate the committed layout with `D1FW_LINK_WRITE_LAYOUT=1
    /// cargo test -p d1fw-ee-link-contract layout`.
    #[test]
    fn layout_matches_the_committed_spec() {
        let path = spec_path("1.layout.json");
        let generated = format!(
            "{}\n",
            serde_json::to_string_pretty(&document()).expect("serialize the layout")
        );
        if std::env::var_os("D1FW_LINK_WRITE_LAYOUT").is_some() {
            std::fs::write(&path, &generated).expect("write the layout");
        }
        let committed = std::fs::read_to_string(&path).expect("read the committed layout");
        assert!(
            committed == generated,
            "{COMMITTED_PATH} differs from the definitions; regenerate it with \
             D1FW_LINK_WRITE_LAYOUT=1 cargo test -p d1fw-ee-link-contract layout, and treat any \
             difference as a contract change"
        );
    }
}
