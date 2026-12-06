//! The machine-readable layout of `end_effector_calibration.shm/1`.
//!
//! [`document`] describes the three messages, their codes, the services'
//! iceoryx2 settings and the timing rules, as computed from this crate's own
//! definitions. The committed
//! `spec/end_effector_calibration.shm/1.layout.json` must equal it, and its
//! SHA-256 is pinned in [`CALIBRATION_LAYOUT_SHA256`].

use serde_json::{Value, json};

use crate::{
    ANSWER_TIMEOUT_MS, CONTRACT, CONTROL_ABSENT_MS, ICEORYX2_VERSION, MAX_DURATION_MS,
    MAX_LABEL_BYTES, MAX_PROCEDURE_ID_BYTES, MAX_PROCEDURES, MAX_RUN_MESSAGE_BYTES, MAX_STEP_BYTES,
    MAX_STEPS, MESSAGE_LEN, MIN_DURATION_MS, Op, PROCEDURE_LEN, PROCEDURES_LEN, REPORT_PERIOD_MS,
    REPORT_STALE_MS, RUN_LEN, RunState, SCHEMA_VERSION, START_DEADLINE_MS, Status, names,
    ports::{REPORT_TOPIC, REQUEST_RPC},
    wire,
};

/// The repository-relative path of the committed layout.
pub const COMMITTED_PATH: &str = "spec/end_effector_calibration.shm/1.layout.json";

/// The SHA-256 of the committed layout file.
///
/// Version 1 of the contract is frozen once released: a change to a
/// message, a code or a service setting is version 2, in its own
/// `2.layout.json`.
pub const CALIBRATION_LAYOUT_SHA256: &str =
    "7fa56bb58815c86f10703cb2debcb5068adff545e724ceac9a620a15e58f99e1";

fn field_size<T, F>(_: fn(&T) -> &F) -> usize {
    core::mem::size_of::<F>()
}

macro_rules! message {
    ($ty:ident, { $($field:ident : $kind:expr),* $(,)? }) => {{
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

/// Every message.
#[must_use]
pub fn messages() -> Vec<Value> {
    vec![
        message!(Report, {
            schema_version: "u32",
            state: "u32",
            instance_id: "u64",
            seq: "u64",
            mono_ns: "u64",
            descriptor_generation: "u64",
            run_id: "u64",
            procedures_len: "u32",
            run_len: "u32",
            procedures: format!("u8[{PROCEDURES_LEN}]"),
            run: format!("u8[{RUN_LEN}]"),
        }),
        message!(Request, {
            schema_version: "u32",
            op: "u32",
            instance_id: "u64",
            seq: "u64",
            mono_ns: "u64",
            target_instance_id: "u64",
            descriptor_generation: "u64",
            start_by_mono_ns: "u64",
            run_id: "u64",
            procedure: format!("u8[{PROCEDURE_LEN}]"),
        }),
        message!(Response, {
            schema_version: "u32",
            status: "u32",
            instance_id: "u64",
            seq: "u64",
            mono_ns: "u64",
            run_id: "u64",
            message: format!("u8[{MESSAGE_LEN}]"),
        }),
    ]
}

/// The whole layout document.
#[must_use]
pub fn document() -> Value {
    let states: serde_json::Map<String, Value> = RunState::ALL
        .iter()
        .map(|state| (state.as_str().to_owned(), json!(state.code())))
        .collect();
    let ops: serde_json::Map<String, Value> = Op::ALL
        .iter()
        .map(|op| (op.as_str().to_owned(), json!(op.code())))
        .collect();
    let statuses: serde_json::Map<String, Value> = Status::ALL
        .iter()
        .map(|status| (status.as_str().to_owned(), json!(status.code())))
        .collect();
    json!({
        "contract": CONTRACT,
        "schema_version": SCHEMA_VERSION,
        "iceoryx2": ICEORYX2_VERSION,
        "byte_order": "little",
        "root": "the root and prefix of end_effector.shm/1",
        "default_services": format!("omakase/ee/<side>/{{{},{}}}", names::REPORT, names::REQUEST),
        "limits": {
            "PROCEDURES_LEN": PROCEDURES_LEN,
            "RUN_LEN": RUN_LEN,
            "PROCEDURE_LEN": PROCEDURE_LEN,
            "MESSAGE_LEN": MESSAGE_LEN,
            "MAX_PROCEDURE_ID_BYTES": MAX_PROCEDURE_ID_BYTES,
            "MAX_PROCEDURES": MAX_PROCEDURES,
            "MAX_STEPS": MAX_STEPS,
            "MAX_LABEL_BYTES": MAX_LABEL_BYTES,
            "MAX_STEP_BYTES": MAX_STEP_BYTES,
            "MAX_RUN_MESSAGE_BYTES": MAX_RUN_MESSAGE_BYTES,
            "MIN_DURATION_MS": MIN_DURATION_MS,
            "MAX_DURATION_MS": MAX_DURATION_MS,
        },
        "timing_ms": {
            "REPORT_PERIOD_MS": REPORT_PERIOD_MS,
            "REPORT_STALE_MS": REPORT_STALE_MS,
            "START_DEADLINE_MS": START_DEADLINE_MS,
            "ANSWER_TIMEOUT_MS": ANSWER_TIMEOUT_MS,
            "CONTROL_ABSENT_MS": CONTROL_ABSENT_MS,
        },
        "codes": {
            "states": states,
            "ops": ops,
            "statuses": statuses,
        },
        "messages": messages(),
        "services": [
            {
                "suffix": names::REPORT,
                "pattern": "publish_subscribe",
                "payload": "Report",
                "publisher": "provider",
                "subscriber": "daemon",
                "history_size": REPORT_TOPIC.history_size,
                "subscriber_max_buffer_size": REPORT_TOPIC.buffer_size,
                "enable_safe_overflow": REPORT_TOPIC.safe_overflow,
                "max_publishers": REPORT_TOPIC.max_publishers,
                "max_subscribers": REPORT_TOPIC.max_subscribers,
            },
            {
                "suffix": names::REQUEST,
                "pattern": "request_response",
                "request": "Request",
                "response": "Response",
                "server": "provider",
                "client": "daemon",
                "max_servers": REQUEST_RPC.max_servers,
                "max_clients": REQUEST_RPC.max_clients,
                "max_active_requests_per_client": REQUEST_RPC.max_active_requests_per_client,
                "max_response_buffer_size": REQUEST_RPC.max_response_buffer_size,
                "enable_safe_overflow_for_requests": false,
                "enable_safe_overflow_for_responses": false,
            },
        ],
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    fn spec_path(file: &str) -> std::path::PathBuf {
        std::path::Path::new(env!("CARGO_MANIFEST_DIR"))
            .join("../../spec/end_effector_calibration.shm")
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
        for state in RunState::ALL {
            let row = format!("| {} | `{}` |", state.code(), state.as_str());
            assert!(text.contains(&row), "missing state row {row}");
        }
        for status in Status::ALL {
            let row = format!("| {} | `{}` |", status.code(), status.as_str());
            assert!(text.contains(&row), "missing status row {row}");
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
            hex, CALIBRATION_LAYOUT_SHA256,
            "{COMMITTED_PATH} changed: version 1 is frozen; a layout change is version 2"
        );
    }

    /// Regenerate the committed layout with `D1FW_CALIBRATION_WRITE_LAYOUT=1
    /// cargo test -p d1fw-ee-calibration layout`.
    #[test]
    fn layout_matches_the_committed_spec() {
        let path = spec_path("1.layout.json");
        let generated = format!(
            "{}\n",
            serde_json::to_string_pretty(&document()).expect("serialize the layout")
        );
        if std::env::var_os("D1FW_CALIBRATION_WRITE_LAYOUT").is_some() {
            std::fs::write(&path, &generated).expect("write the layout");
        }
        let committed = std::fs::read_to_string(&path).expect("read the committed layout");
        assert!(
            committed == generated,
            "{COMMITTED_PATH} differs from the definitions; regenerate it with \
             D1FW_CALIBRATION_WRITE_LAYOUT=1 cargo test -p d1fw-ee-calibration layout"
        );
    }
}
