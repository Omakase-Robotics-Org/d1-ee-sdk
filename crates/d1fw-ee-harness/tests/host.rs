//! The host against the SDK's own provider: the declaration, validation and
//! statuses, the stop, the relay's gates over a simulated device, and the
//! lifecycle of a provider process.

// Linux only: d1-ee-sdk's shared-memory transport opens its segments
// under /dev/shm.
#![cfg(target_os = "linux")]

use std::{
    process::Command,
    sync::{Arc, Mutex, atomic::Ordering},
    time::Duration,
};

use d1fw_canfd::{CanFdBus, CanFdError, CanFdFrame, FrameKind};
use d1fw_ee_harness::{
    Host, HostErrorKind, HostSettings, Recorder, SetRequest, conformance, status,
};
use d1fw_ee_provider::{
    FORCE_PERCENT, FlangeBus, FlangeError, FlangeNames, FlangeOptions, FlangeStatus, Frame,
    GRIP_FORCE, GripForce, GripPreset, ServeOptions, ShmRoot, TEST_TOOL, TestProvider, TxKind,
    contract::clock::wall_clock_us, contract::flange,
};
use serde_json::{Value, json};

const WAIT: Duration = Duration::from_secs(10);

async fn served(
    root: &ShmRoot,
) -> (
    Host,
    Arc<d1fw_ee_provider::TestRecord>,
    d1fw_ee_provider::ProviderHandle,
) {
    let host = Host::start(HostSettings::new("a", root.clone()));
    let provider = TestProvider::default();
    let record = provider.record();
    let handle = d1fw_ee_provider::serve(
        Arc::new(provider),
        ServeOptions::new(root.clone(), host.names().clone()),
    )
    .await
    .expect("serve the test provider");
    host.until_available(WAIT).await;
    (host, record, handle)
}

#[tokio::test(flavor = "multi_thread")]
async fn commands_are_validated_and_answered_with_the_daemons_statuses() {
    let root = ShmRoot::scratch();
    let (host, record, _handle) = served(&root).await;
    let descriptor = host.descriptor().expect("accepted");
    assert_eq!(descriptor.tool, Some(TEST_TOOL));

    assert_eq!(status(&host.set(&SetRequest::openness(0.25)).await), 200);
    assert_eq!(record.sets.lock().unwrap().len(), 1);
    assert_eq!(status(&host.set(&SetRequest::openness(1.5)).await), 422);
    let undeclared = SetRequest {
        extra: Some(serde_json::Map::from_iter([("force".to_owned(), 1.into())])),
        ..SetRequest::openness(0.5)
    };
    assert_eq!(status(&host.set(&undeclared).await), 422);
    assert_eq!(
        status(
            &host
                .set(&SetRequest::openness(0.0).grip(GripPreset::Firm))
                .await
        ),
        200
    );
    assert_eq!(
        record.sets.lock().unwrap().len(),
        2,
        "refused sets never reach it"
    );

    *record.fail_next_set.lock().unwrap() = Some(d1fw_ee_provider::ProviderError::new(
        d1fw_ee_provider::ErrorKind::Refused,
        "busy",
    ));
    let refused = host.set(&SetRequest::openness(0.5)).await.unwrap_err();
    assert_eq!(refused.kind, HostErrorKind::Refused);
    assert_eq!(refused.http_status(), 409);

    let stamp = wall_clock_us();
    host.joints(vec![0.5], stamp).await.expect("joints");
    let stale = host.joints(vec![0.4], stamp).await.unwrap_err();
    assert_eq!(stale.http_status(), 409);
    assert_eq!(
        host.joints(vec![2.0], stamp + 1)
            .await
            .unwrap_err()
            .http_status(),
        422
    );

    host.stop().await.expect("stop");
    assert!(record.stops.load(Ordering::Relaxed) >= 1);
    host.clear_fault().await.expect("clear_fault");
    let registers = host.registers(None).await.expect("registers");
    assert_eq!(registers.entries.len(), 1);
    assert_eq!(
        host.registers(Some(vec!["nope".to_owned()]))
            .await
            .unwrap_err()
            .http_status(),
        422
    );
    let state = host.read().await.expect("a state");
    assert!(state.live);
    assert_eq!(state.velocity.len(), 1, "joint_velocity is declared");
    assert!(state.effort.is_empty(), "joint_effort is not");
}

#[tokio::test(flavor = "multi_thread")]
async fn a_pinned_model_refuses_another_declaration() {
    let root = ShmRoot::scratch();
    let mut settings = HostSettings::new("a", root.clone());
    settings.expect_model = Some("acme/other".to_owned());
    let host = Host::start(settings);
    let _handle = d1fw_ee_provider::serve(
        Arc::new(TestProvider::default()),
        ServeOptions::new(root.clone(), host.names().clone()),
    )
    .await
    .expect("serve");
    host.until("a refusal", WAIT, |host| {
        host.unavailable_reason()
            .is_some_and(|reason| reason.contains("pins"))
    })
    .await;
    assert!(host.descriptor().is_none());
}

/// A device that answers every frame with the same frame, id + 1.
#[derive(Clone, Default)]
struct Echo {
    replies: Arc<Mutex<Vec<CanFdFrame>>>,
}

impl CanFdBus for Echo {
    fn send(&self, frame: &CanFdFrame) -> Result<(), CanFdError> {
        self.replies
            .lock()
            .unwrap()
            .push(CanFdFrame::new(frame.id + 1, frame.data.clone()));
        Ok(())
    }

    fn recv(&self, timeout: Duration) -> Result<Option<CanFdFrame>, CanFdError> {
        let reply = {
            let mut replies = self.replies.lock().unwrap();
            (!replies.is_empty()).then(|| replies.remove(0))
        };
        if reply.is_none() {
            std::thread::sleep(timeout.min(Duration::from_millis(1)));
        }
        Ok(reply)
    }

    fn close(&self) {}
}

#[tokio::test(flavor = "multi_thread")]
async fn the_relay_gates_motion_on_the_latch_and_reports_the_arm_fault() {
    let root = ShmRoot::scratch();
    let recorder = Recorder::new(Echo::default());
    let host = Host::start_with_flange_channel(
        HostSettings::new("a", root.clone()),
        Arc::new(recorder.clone()),
    );
    let bus = Arc::new(
        FlangeBus::open(FlangeOptions::new(
            root.clone(),
            FlangeNames::new(&flange::default_base("a")).unwrap(),
        ))
        .expect("open the flange"),
    );
    let waiting = Arc::clone(&bus);
    tokio::task::spawn_blocking(move || waiting.wait_admitted(Duration::from_secs(5)))
        .await
        .unwrap()
        .expect("admitted");

    let send = |kind| {
        let bus = Arc::clone(&bus);
        async move {
            tokio::task::spawn_blocking(move || bus.send(&Frame::standard(0x10, vec![1, 2]), kind))
                .await
                .unwrap()
        }
    };
    send(TxKind::Motion).await.expect("motion passes");
    let reply = {
        let bus = Arc::clone(&bus);
        tokio::task::spawn_blocking(move || bus.recv(Duration::from_secs(1)))
            .await
            .unwrap()
            .expect("receive")
            .expect("an answer")
    };
    assert_eq!(reply.frame.id, 0x11);
    assert_eq!(recorder.take_kinds(), vec![FrameKind::Motion]);

    host.latch(true);
    tokio::time::sleep(Duration::from_millis(200)).await;
    assert!(
        send(TxKind::Motion).await.is_err(),
        "motion refused under the latch"
    );
    send(TxKind::Stop).await.expect("a stop passes the latch");
    tokio::time::sleep(Duration::from_millis(50)).await;
    assert_eq!(recorder.take_kinds(), vec![FrameKind::Stop]);
    host.latch(false);

    host.set_arm_faulted(true);
    let deadline = std::time::Instant::now() + Duration::from_secs(2);
    while !bus.arm_faulted() {
        assert!(
            std::time::Instant::now() < deadline,
            "arm_faulted never set"
        );
        tokio::time::sleep(Duration::from_millis(5)).await;
    }
}

#[tokio::test(flavor = "multi_thread")]
async fn the_test_provider_process_follows_the_lifecycle() {
    let root = ShmRoot::scratch();
    let host = Host::start(HostSettings::new("a", root.clone()));
    let observed = conformance::lifecycle(&host, || {
        let mut command = Command::new(env!("CARGO_BIN_EXE_d1-ee-test-provider"));
        command.args(["--side", "a", "--state-period-ms", "50"]);
        command
    })
    .await;
    assert_eq!(observed.descriptor.model, "test/one-joint");
    assert_eq!(
        observed.verbs,
        vec!["set", "clear_fault", "registers", "joints", "stop"]
    );
}

async fn served_with(
    root: &ShmRoot,
    provider: TestProvider,
) -> (
    Host,
    Arc<d1fw_ee_provider::TestRecord>,
    d1fw_ee_provider::ProviderHandle,
) {
    let host = Host::start(HostSettings::new("a", root.clone()));
    let record = provider.record();
    let handle = d1fw_ee_provider::serve(
        Arc::new(provider),
        ServeOptions::new(root.clone(), host.names().clone()),
    )
    .await
    .expect("serve the test provider");
    host.until_available(WAIT).await;
    (host, record, handle)
}

fn last_extra(record: &d1fw_ee_provider::TestRecord) -> Option<serde_json::Map<String, Value>> {
    record
        .sets
        .lock()
        .unwrap()
        .last()
        .expect("a set reached the provider")
        .extra
        .clone()
}

/// The daemon's rules for `force_percent` (spec §9.1), whatever the side's
/// provider: out of range, beside a grip or a torque, or inside `extra`, it
/// is refused before the wire.
async fn refuses_malformed_force_percent(host: &Host, record: &d1fw_ee_provider::TestRecord) {
    let before = record.sets.lock().unwrap().len();
    for request in [
        SetRequest::openness(0.0).force_percent(-0.5),
        SetRequest::openness(0.0).force_percent(100.5),
        SetRequest::openness(0.0).force_percent(f64::NAN),
        SetRequest::openness(0.0).force_percent(f64::INFINITY),
        SetRequest::openness(0.0)
            .grip(GripPreset::Firm)
            .force_percent(50.0),
        SetRequest {
            torque_nm: Some(0.5),
            ..SetRequest::openness(0.0).force_percent(50.0)
        },
        SetRequest {
            extra: Some(serde_json::Map::from_iter([(
                FORCE_PERCENT.to_owned(),
                Value::from(50.0),
            )])),
            ..SetRequest::openness(0.0)
        },
    ] {
        assert_eq!(status(&host.set(&request).await), 422, "{request:?}");
    }
    assert_eq!(
        record.sets.lock().unwrap().len(),
        before,
        "refused sets never reach the provider"
    );
}

#[tokio::test(flavor = "multi_thread")]
async fn force_percent_reaches_a_provider_that_declares_it() {
    let root = ShmRoot::scratch();
    let mut descriptor = TestProvider::gripper_descriptor();
    descriptor
        .capabilities
        .set_extra
        .push(FORCE_PERCENT.to_owned());
    let (host, record, _handle) =
        served_with(&root, TestProvider::with_descriptor(descriptor)).await;

    let request = SetRequest {
        extra: Some(serde_json::Map::from_iter([(
            "speed".to_owned(),
            Value::from(2),
        )])),
        ..SetRequest::openness(0.0).force_percent(40.0)
    };
    assert_eq!(status(&host.set(&request).await), 200);
    assert_eq!(
        Value::Object(last_extra(&record).expect("an extra")),
        json!({"speed": 2, FORCE_PERCENT: 40.0}),
        "merged beside the client's own extra keys"
    );
    assert_eq!(status(&host.set(&SetRequest::openness(1.0)).await), 200);
    assert_eq!(last_extra(&record), None, "absent, nothing is added");
    refuses_malformed_force_percent(&host, &record).await;

    // The test provider publishes no report: a declaring provider without
    // one is served as none.
    let state = host.read().await.expect("a state");
    assert_eq!(host.grip_force(&state), None);
    let mut reported = state.clone();
    reported.detail = Some(d1fw_ee_provider::Detail {
        schema: "test.position/1".to_owned(),
        data: json!({GRIP_FORCE: GripForce::fixed(Some(40.0))}),
    });
    assert_eq!(
        host.grip_force(&reported),
        Some(GripForce::fixed(Some(40.0)))
    );
    reported.detail = Some(d1fw_ee_provider::Detail {
        schema: "test.position/1".to_owned(),
        data: json!({GRIP_FORCE: {"mode": "fixed", "requested_percent": 400.0}}),
    });
    assert_eq!(host.grip_force(&reported), None, "a malformed report");
}

#[tokio::test(flavor = "multi_thread")]
async fn force_percent_is_dropped_for_a_provider_that_does_not_declare_it() {
    let root = ShmRoot::scratch();
    let (host, record, _handle) = served(&root).await;

    let state = host.read().await.expect("a state");
    assert_eq!(host.grip_force(&state), Some(GripForce::not_taken(None)));

    assert_eq!(
        status(
            &host
                .set(&SetRequest::openness(0.0).force_percent(70.0))
                .await
        ),
        200,
        "accepted although the provider does not take it"
    );
    assert_eq!(last_extra(&record), None, "dropped before the wire");
    assert_eq!(
        host.grip_force(&state),
        Some(GripForce::not_taken(Some(70.0)))
    );
    let speed = SetRequest {
        extra: Some(serde_json::Map::from_iter([(
            "speed".to_owned(),
            Value::from(1),
        )])),
        ..SetRequest::openness(0.5).force_percent(10.0)
    };
    assert_eq!(status(&host.set(&speed).await), 200);
    assert_eq!(
        Value::Object(last_extra(&record).expect("an extra")),
        json!({"speed": 1}),
        "the client's own extra keys pass unchanged"
    );
    assert_eq!(status(&host.set(&SetRequest::openness(1.0)).await), 200);
    assert_eq!(host.grip_force(&state), Some(GripForce::not_taken(None)));
    refuses_malformed_force_percent(&host, &record).await;
}

/// Remove every file of `root`'s services: the POSIX shared-memory objects
/// under its prefix, as systemd-logind's `RemoveIPC=yes` removes every one
/// its account owns when that account's last login session ends, and the
/// static configurations, as d1-firmwared removes the ones left without
/// their dynamic segment before it opens its services afresh.
fn remove_services(root: &ShmRoot) {
    for entry in std::fs::read_dir("/dev/shm").unwrap().flatten() {
        if entry
            .file_name()
            .to_string_lossy()
            .starts_with(root.prefix())
        {
            std::fs::remove_file(entry.path()).unwrap();
        }
    }
    let services = std::path::Path::new(root.root_path()).join("services");
    for entry in std::fs::read_dir(services).unwrap().flatten() {
        std::fs::remove_file(entry.path()).unwrap();
    }
}

/// The services removed under a running provider and the daemon's side
/// opened afresh, twice: the provider notices, opens its services again, and
/// the new side takes it back and has its commands served, without a
/// restart.
#[tokio::test(flavor = "multi_thread")]
async fn a_provider_opens_its_services_again_after_they_were_removed() {
    let root = ShmRoot::scratch();
    let (mut host, record, _handle) = served(&root).await;
    for removal in 1..=2 {
        remove_services(&root);
        drop(host);
        host = Host::start(HostSettings::new("a", root.clone()));
        host.until_available(WAIT).await;
        assert_eq!(status(&host.set(&SetRequest::openness(0.25)).await), 200);
        assert_eq!(record.sets.lock().unwrap().len(), removal);
        assert!(host.read().await.expect("a state").live);
    }
}

/// More frames than the window, each answered: after a relay binds the
/// provider afresh, the frames published before must not hold it shut.
const ROUND_TRIPS: u64 = flange::TX_WINDOW + 8;

/// `ROUND_TRIPS` frames through the relay, each answered by `Echo`.
async fn round_trips(bus: &Arc<FlangeBus>) {
    let bus = Arc::clone(bus);
    tokio::task::spawn_blocking(move || {
        for index in 0..ROUND_TRIPS {
            bus.send(&Frame::standard(0x10, vec![1, 2]), TxKind::Read)
                .unwrap_or_else(|error| panic!("frame {index} through the relay: {error}"));
            let reply = bus
                .recv(Duration::from_secs(1))
                .expect("receive")
                .unwrap_or_else(|| panic!("an answer to frame {index}"));
            assert_eq!(reply.frame.id, 0x11);
        }
    })
    .await
    .unwrap();
}

fn admitted(bus: &Arc<FlangeBus>) -> tokio::task::JoinHandle<Result<FlangeStatus, FlangeError>> {
    let waiting = Arc::clone(bus);
    tokio::task::spawn_blocking(move || waiting.wait_admitted(WAIT))
}

fn flange_bus(root: &ShmRoot) -> Arc<FlangeBus> {
    Arc::new(
        FlangeBus::open(FlangeOptions::new(
            root.clone(),
            FlangeNames::new(&flange::default_base("a")).unwrap(),
        ))
        .expect("open the flange"),
    )
}

/// The same for the flange channel, twice: the provider's channel opens its
/// services again, is admitted by the new relay, and carries frames both
/// ways, beyond the window of frames it published on the removed services.
#[tokio::test(flavor = "multi_thread")]
async fn a_flange_channel_opens_its_services_again_after_they_were_removed() {
    let root = ShmRoot::scratch();
    let recorder = Recorder::new(Echo::default());
    let mut host = Host::start_with_flange_channel(
        HostSettings::new("a", root.clone()),
        Arc::new(recorder.clone()),
    );
    let bus = flange_bus(&root);
    admitted(&bus).await.unwrap().expect("admitted");
    round_trips(&bus).await;
    for removal in 1..=2 {
        remove_services(&root);
        drop(host);
        host = Host::start_with_flange_channel(
            HostSettings::new("a", root.clone()),
            Arc::new(recorder.clone()),
        );
        // Past one check period and the old relay's last status going stale,
        // so the admission waited for is the new relay's.
        tokio::time::sleep(Duration::from_millis(1600)).await;
        admitted(&bus)
            .await
            .unwrap()
            .unwrap_or_else(|error| panic!("admitted after removal {removal}: {error}"));
        round_trips(&bus).await;
    }
}

/// The relay restarted under a running provider (the daemon restarted, no
/// segment removed): the new relay counts `tx_seq_seen` from 0, and the
/// provider's frames still flow.
#[tokio::test(flavor = "multi_thread")]
async fn a_flange_channel_carries_frames_after_the_relay_restarted() {
    let root = ShmRoot::scratch();
    let recorder = Recorder::new(Echo::default());
    let host = Host::start_with_flange_channel(
        HostSettings::new("a", root.clone()),
        Arc::new(recorder.clone()),
    );
    let bus = flange_bus(&root);
    admitted(&bus).await.unwrap().expect("admitted");
    round_trips(&bus).await;
    drop(host);
    // Past the old relay's last status going stale.
    tokio::time::sleep(Duration::from_millis(600)).await;
    let _host = Host::start_with_flange_channel(
        HostSettings::new("a", root.clone()),
        Arc::new(recorder.clone()),
    );
    admitted(&bus)
        .await
        .unwrap()
        .expect("admitted by the restarted relay");
    round_trips(&bus).await;
}
