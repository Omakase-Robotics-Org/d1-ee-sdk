//! The public layouts of 0.2.0, 0.3.0 and 0.3.1 still compile:
//! `ServeOptions` built as a struct literal with exactly those six fields and
//! passed to `serve(provider, options)`, and the test-support `TestRecord`
//! read through exactly its 0.3.1 public fields.

use std::{
    sync::{
        Mutex,
        atomic::{AtomicU64, AtomicUsize},
    },
    time::Duration,
};

use d1fw_ee_provider::{
    ProviderError, ServeOptions, ServiceNames, SetCommand, ShmRoot, TestProvider, TestRecord, serve,
};

#[test]
fn serve_options_literal() {
    let scratch = ShmRoot::scratch();
    let options = ServeOptions {
        root: scratch.clone(),
        names: ServiceNames::new("vendor/ee/literal").unwrap(),
        node_name: "literal".to_owned(),
        state_period: Duration::from_millis(20),
        heartbeat_period: Duration::from_millis(50),
        daemon_stale_after: Duration::from_millis(500),
    };
    // Constructed, not awaited: the point is that this call compiles.
    let future = serve(std::sync::Arc::new(TestProvider::default()), options);
    drop(future);
}

/// `TestRecord` has a private field (the jaw position), so it never had a
/// struct literal outside the crate; what a test can write is a pattern
/// naming its public fields. This one names every 0.3.1 public field with
/// its 0.3.1 type, and the file compiles against 0.3.1 unchanged.
#[test]
fn test_record_fields() {
    let provider = TestProvider::default();
    let record = provider.record();
    let TestRecord {
        sets,
        joints,
        stops,
        clear_faults,
        register_reads,
        presence,
        fault,
        fail_next_set,
        stroke_ms,
        ..
    } = &*record;
    let _: &Mutex<Vec<SetCommand>> = sets;
    let _: &Mutex<Vec<(Vec<f64>, u64)>> = joints;
    let _: &AtomicUsize = stops;
    let _: &AtomicUsize = clear_faults;
    let _: &Mutex<Vec<Option<Vec<String>>>> = register_reads;
    let _: &Mutex<Vec<bool>> = presence;
    let _: &Mutex<Option<String>> = fault;
    let _: &Mutex<Option<ProviderError>> = fail_next_set;
    let _: &AtomicU64 = stroke_ms;
    let _: f64 = record.position();
}
