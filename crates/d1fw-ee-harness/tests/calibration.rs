//! The calibration procedures (`end_effector_calibration.shm/1`) of the
//! SDK's own provider: the conformance run, a run to its end, the bound,
//! the provider's own refusal, an abort of a procedure that moves, and the
//! exclusivity with the daemon's `joints`.

use std::{
    sync::{Arc, atomic::Ordering},
    time::Duration,
};

use d1fw_ee_calibration::{RunState, Status};
use d1fw_ee_harness::{CalibrationDaemon, Host, HostSettings, conformance};
use d1fw_ee_provider::{
    ErrorKind, ProviderError, ProviderHandle, ServeOptions, ShmRoot, TestProvider, TestRecord,
    contract::clock::wall_clock_us,
};

const WAIT: Duration = Duration::from_secs(10);

struct Side {
    host: Host,
    daemon: CalibrationDaemon,
    record: Arc<TestRecord>,
    _handle: ProviderHandle,
}

async fn side(root: &ShmRoot, calibrate_ms: u64) -> Side {
    let host = Host::start(HostSettings::new("a", root.clone()));
    let daemon = CalibrationDaemon::start(root, host.names().base());
    let provider = TestProvider::default();
    let record = provider.record();
    record.calibrate_ms.store(calibrate_ms, Ordering::Relaxed);
    let handle = d1fw_ee_provider::serve(
        Arc::new(provider),
        ServeOptions::new(root.clone(), host.names().clone()),
    )
    .await
    .expect("serve the test provider");
    host.until_available(WAIT).await;
    daemon.until_reported(WAIT).await;
    // The provider takes the daemon as present on its first control sample.
    tokio::time::sleep(Duration::from_millis(150)).await;
    Side {
        host,
        daemon,
        record,
        _handle: handle,
    }
}

#[tokio::test(flavor = "multi_thread")]
async fn the_sdk_provider_passes_the_calibration_conformance() {
    let root = ShmRoot::scratch();
    let side = side(&root, 1500).await;
    let report = conformance::calibration(&side.daemon, &side.host, "hold").await;
    assert_eq!(report.procedures, ["hold", "sweep"]);
    assert!(report.statuses.contains(&Status::Refused));
    assert!(side.record.stops.load(Ordering::Relaxed) >= 1);
}

#[tokio::test(flavor = "multi_thread")]
async fn a_run_ends_succeeded_with_its_result() {
    let root = ShmRoot::scratch();
    let side = side(&root, 100).await;
    let (run_id, answer) = side.daemon.start_run("hold").await;
    assert_eq!(answer.unwrap().status, Status::Ok);
    let run = side
        .daemon
        .until_run(run_id, "succeeded", WAIT, |run| {
            run.state == RunState::Succeeded
        })
        .await;
    assert_eq!(run.report.progress, Some(1.0));
    assert_eq!(run.report.result.unwrap()["procedure"], "hold");
    assert!(run.report.error.is_none());
    assert_eq!(side.record.calibrations_done.load(Ordering::Relaxed), 1);
    // Ended, the side takes commands again.
    side.host
        .set(&d1fw_ee_harness::SetRequest::openness(0.5))
        .await
        .expect("a set after the run");
}

#[tokio::test(flavor = "multi_thread")]
async fn a_run_past_its_bound_fails() {
    let root = ShmRoot::scratch();
    // `hold` declares 2000 ms.
    let side = side(&root, 4000).await;
    let (run_id, answer) = side.daemon.start_run("hold").await;
    assert_eq!(answer.unwrap().status, Status::Ok);
    let run = side
        .daemon
        .until_run(run_id, "failed on its bound", WAIT, |run| {
            run.state == RunState::Failed
        })
        .await;
    assert!(run.report.error.unwrap().contains("2000 ms"));
    assert_eq!(side.record.calibrations_done.load(Ordering::Relaxed), 0);
}

#[tokio::test(flavor = "multi_thread")]
async fn the_providers_own_refusal_refuses_the_start() {
    let root = ShmRoot::scratch();
    let side = side(&root, 100).await;
    *side.record.refuse_next_calibration.lock().unwrap() = Some(ProviderError::new(
        ErrorKind::Refused,
        "the jaw is holding something",
    ));
    let (_, answer) = side.daemon.start_run("hold").await;
    let answer = answer.unwrap();
    assert_eq!(answer.status, Status::Refused);
    assert!(answer.message.contains("holding something"));
    assert!(
        side.daemon.report().unwrap().run.is_none(),
        "no run was started"
    );
}

#[tokio::test(flavor = "multi_thread")]
async fn aborting_a_procedure_that_moves_stops_the_device() {
    let root = ShmRoot::scratch();
    let side = side(&root, 2500).await;
    let (run_id, answer) = side.daemon.start_run("sweep").await;
    assert_eq!(answer.unwrap().status, Status::Ok);
    side.daemon
        .until_run(run_id, "running", WAIT, |run| {
            run.state == RunState::Running
        })
        .await;
    let stops = side.record.stops.load(Ordering::Relaxed);
    side.daemon.abort().await.unwrap();
    side.daemon
        .until_run(run_id, "aborted", WAIT, |run| {
            run.state == RunState::Aborted
        })
        .await;
    tokio::time::sleep(Duration::from_millis(100)).await;
    assert_eq!(side.record.stops.load(Ordering::Relaxed), stops + 1);
    assert_eq!(side.record.calibrations_done.load(Ordering::Relaxed), 0);
}

#[tokio::test(flavor = "multi_thread")]
async fn the_daemons_joints_are_dropped_while_a_run_stands() {
    let root = ShmRoot::scratch();
    let side = side(&root, 1500).await;
    let (run_id, answer) = side.daemon.start_run("hold").await;
    assert_eq!(answer.unwrap().status, Status::Ok);
    side.daemon
        .until_run(run_id, "running", WAIT, |run| {
            run.state == RunState::Running
        })
        .await;
    side.host
        .joints(vec![0.2], wall_clock_us())
        .await
        .expect("the host sends the targets");
    tokio::time::sleep(Duration::from_millis(100)).await;
    assert!(
        side.record.joints.lock().unwrap().is_empty(),
        "no joint target reached the provider"
    );
    side.daemon.abort().await.unwrap();
}
