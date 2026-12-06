//! The direct command lane (`end_effector_lane.shm/1`) of the SDK's own
//! provider: the conformance run, delivery to `Provider::joints`, the
//! exclusivity with the daemon's `joints`, the stop on a lapse, the soft
//! kill, and a provider restart.

use std::{sync::Arc, time::Duration};

use d1fw_ee_harness::{Host, HostSettings, LaneDaemon, SetRequest, conformance};
use d1fw_ee_provider::{
    LaneOptions, ProviderHandle, ServeOptions, ShmRoot, TestProvider, TestRecord,
    contract::clock::wall_clock_us,
    lane_contract::{gate::Verdict, sender::LaneSender},
};

const WAIT: Duration = Duration::from_secs(10);

struct Side {
    host: Host,
    daemon: LaneDaemon,
    record: Arc<TestRecord>,
    handle: Option<ProviderHandle>,
    endpoint: std::path::PathBuf,
    _dir: tempfile::TempDir,
}

async fn serve(
    root: &ShmRoot,
    host: &Host,
    endpoint: &std::path::Path,
) -> (ProviderHandle, Arc<TestRecord>) {
    let provider = TestProvider::default();
    let record = provider.record();
    let mut options = ServeOptions::new(root.clone(), host.names().clone());
    options.lane = Some(LaneOptions::new(endpoint));
    let handle = d1fw_ee_provider::serve(Arc::new(provider), options)
        .await
        .expect("serve the test provider with a lane");
    (handle, record)
}

async fn side(root: &ShmRoot) -> Side {
    let dir = tempfile::Builder::new()
        .prefix("lane")
        .tempdir_in("/tmp")
        .unwrap();
    let endpoint = dir.path().join("a.sock");
    let host = Host::start(HostSettings::new("a", root.clone()));
    let daemon = LaneDaemon::start(root, host.names().base());
    let (handle, record) = serve(root, &host, &endpoint).await;
    host.until_available(WAIT).await;
    daemon.until_offered(WAIT).await;
    Side {
        host,
        daemon,
        record,
        handle: Some(handle),
        endpoint,
        _dir: dir,
    }
}

async fn settle() {
    tokio::time::sleep(Duration::from_millis(60)).await;
}

#[tokio::test(flavor = "multi_thread")]
async fn the_sdk_provider_passes_the_lane_conformance() {
    let root = ShmRoot::scratch();
    let side = side(&root).await;
    let report = conformance::lane(&side.daemon, &side.host).await;
    assert!(report.ceiling, "the test provider declares 200 Hz");
    for verdict in [
        Verdict::NotGranted,
        Verdict::Accepted,
        Verdict::BadToken,
        Verdict::StaleGeneration,
        Verdict::Count,
        Verdict::Limits,
        Verdict::Stale,
        Verdict::Future,
        Verdict::NotNewer,
        Verdict::Keepalive,
        Verdict::KillLatched,
        Verdict::Spent,
        Verdict::Superseded,
        Verdict::Lapsed,
        Verdict::ControlAbsent,
    ] {
        assert!(
            report.verdicts.contains(&verdict),
            "{verdict:?} not checked"
        );
    }
    assert!(side.daemon.error().is_none(), "{:?}", side.daemon.error());
    let malformed = side
        .daemon
        .echoes()
        .iter()
        .any(|echo| echo.verdict == Verdict::Malformed);
    assert!(malformed, "a malformed datagram is echoed");
}

#[tokio::test(flavor = "multi_thread")]
async fn lane_targets_reach_the_provider_and_the_daemons_joints_do_not_while_granted() {
    let root = ShmRoot::scratch();
    let side = side(&root).await;
    // Before a grant the daemon's joints drive the device, as before.
    side.host
        .joints(vec![0.2], wall_clock_us())
        .await
        .expect("the daemon's joints");
    let wait_for = |count: usize| {
        let record = Arc::clone(&side.record);
        async move {
            let deadline = std::time::Instant::now() + WAIT;
            while record.joints.lock().unwrap().len() < count {
                assert!(
                    std::time::Instant::now() < deadline,
                    "joints never reached the provider"
                );
                tokio::time::sleep(Duration::from_millis(5)).await;
            }
        }
    };
    wait_for(1).await;

    let grant = side.daemon.grant("tss");
    settle().await;
    let mut sender = LaneSender::new(&grant.endpoint).unwrap();
    let command = sender.send(&grant.ticket, &[0.7]).unwrap();
    let echo = side
        .daemon
        .verdict(command.sender_instance_id, command.seq, WAIT)
        .await
        .expect("an echo");
    assert_eq!(echo.verdict, Verdict::Accepted);
    wait_for(2).await;
    assert_eq!(
        side.record.joints.lock().unwrap()[1],
        (vec![0.7], command.timestamp_us)
    );

    // While granted, the daemon's joints are dropped and its set refused.
    side.host
        .joints(vec![0.1], wall_clock_us())
        .await
        .expect("published");
    tokio::time::sleep(Duration::from_millis(150)).await;
    assert_eq!(side.record.joints.lock().unwrap().len(), 2);
    let refused = side.host.set(&SetRequest::openness(0.3)).await.unwrap_err();
    assert!(refused.message.contains("lane"), "{refused:?}");
    assert!(side.record.sets.lock().unwrap().is_empty());

    // Released, the daemon's path drives the device again.
    side.daemon.revoke();
    settle().await;
    side.host
        .joints(vec![0.15], wall_clock_us())
        .await
        .expect("published");
    wait_for(3).await;
    side.host
        .set(&SetRequest::openness(0.3))
        .await
        .expect("a set once the lane is released");
}

#[tokio::test(flavor = "multi_thread")]
async fn a_silent_writer_is_stopped_once() {
    let root = ShmRoot::scratch();
    let side = side(&root).await;
    let grant = side.daemon.grant("tss");
    settle().await;
    let mut sender = LaneSender::new(&grant.endpoint).unwrap();
    let mut ticket = grant.ticket;
    ticket.keepalive_ms = 100;
    let stops_before = side.record.stops.load(std::sync::atomic::Ordering::Relaxed);
    for _ in 0..5 {
        sender.send(&ticket, &[0.5]).unwrap();
        tokio::time::sleep(Duration::from_millis(40)).await;
    }
    assert_eq!(
        side.record.stops.load(std::sync::atomic::Ordering::Relaxed),
        stops_before,
        "a writer within its keep-alive is not stopped"
    );
    tokio::time::sleep(Duration::from_millis(400)).await;
    assert_eq!(
        side.record.stops.load(std::sync::atomic::Ordering::Relaxed),
        stops_before + 1,
        "a lapsed writer stops the device once"
    );
}

/// A stop takes effect against every lane target not yet applied: one in
/// flight finishes before the stop runs, one waiting behind it is dropped,
/// so the device never moves after the stop.
#[tokio::test(flavor = "multi_thread")]
async fn no_lane_target_reaches_the_device_after_a_stop() {
    let root = ShmRoot::scratch();
    let side = side(&root).await;
    side.record
        .joints_ms
        .store(150, std::sync::atomic::Ordering::Relaxed);
    let grant = side.daemon.grant("tss");
    settle().await;
    let mut sender = LaneSender::new(&grant.endpoint).unwrap();
    // The first target is taken and in flight for 150 ms; the second waits
    // behind it.
    sender.send(&grant.ticket, &[0.7]).unwrap();
    tokio::time::sleep(Duration::from_millis(40)).await;
    sender.send(&grant.ticket, &[0.3]).unwrap();
    tokio::time::sleep(Duration::from_millis(20)).await;
    side.host.stop().await.expect("the stop is answered");
    tokio::time::sleep(Duration::from_millis(500)).await;
    let motions = side.record.motions.lock().unwrap().clone();
    assert_eq!(
        motions.last().map(String::as_str),
        Some("stop"),
        "{motions:?}"
    );
    assert!(!motions.contains(&"joints 0.3".to_owned()), "{motions:?}");
}

#[tokio::test(flavor = "multi_thread")]
async fn a_soft_kill_stops_the_device_and_refuses_the_lane_by_every_rule() {
    let root = ShmRoot::scratch();
    let side = side(&root).await;
    let grant = side.daemon.grant("tss");
    settle().await;
    let mut sender = LaneSender::new(&grant.endpoint).unwrap();
    sender.send(&grant.ticket, &[0.5]).unwrap();
    // The daemon's soft kill: the lane control (latch, new generation, stop
    // generation) and the stop request on end_effector.shm/1.
    side.daemon.soft_kill();
    side.host.stop().await.expect("the stop is answered");
    settle().await;
    let command = sender.send(&grant.ticket, &[0.6]).unwrap();
    let echo = side
        .daemon
        .verdict(command.sender_instance_id, command.seq, WAIT)
        .await
        .unwrap();
    assert_eq!(echo.verdict, Verdict::KillLatched);
    // Latch released, the old grant is still dead: its generation is gone.
    side.daemon.set_latched(false);
    settle().await;
    let command = sender.send(&grant.ticket, &[0.6]).unwrap();
    let echo = side
        .daemon
        .verdict(command.sender_instance_id, command.seq, WAIT)
        .await
        .unwrap();
    assert_eq!(echo.verdict, Verdict::NotGranted);
    assert!(side.record.stops.load(std::sync::atomic::Ordering::Relaxed) >= 1);
    let joints = side.record.joints.lock().unwrap().clone();
    assert!(
        joints.iter().all(|(targets, _)| targets != &vec![0.6]),
        "{joints:?}"
    );
}

#[tokio::test(flavor = "multi_thread")]
async fn a_grant_made_against_a_previous_provider_instance_is_refused() {
    let root = ShmRoot::scratch();
    let mut side = side(&root).await;
    let grant = side.daemon.grant("tss");
    let old = side.daemon.offer().unwrap().instance_id;
    drop(side.handle.take());
    let (handle, _record) = serve(&root, &side.host, &side.endpoint).await;
    side.handle = Some(handle);
    let deadline = std::time::Instant::now() + WAIT;
    while side
        .daemon
        .offer()
        .is_none_or(|offer| offer.instance_id == old)
    {
        assert!(
            std::time::Instant::now() < deadline,
            "no offer from the new instance"
        );
        tokio::time::sleep(Duration::from_millis(10)).await;
    }
    // The new instance takes its first control sample with the daemon's
    // next periodic publication, up to one control period after it opened.
    tokio::time::sleep(Duration::from_millis(
        2 * d1fw_ee_lane::CONTROL_PERIOD_MS + 50,
    ))
    .await;
    let mut sender = LaneSender::new(&grant.endpoint).unwrap();
    let command = sender.send(&grant.ticket, &[0.5]).unwrap();
    let echo = side
        .daemon
        .verdict(command.sender_instance_id, command.seq, WAIT)
        .await
        .unwrap();
    assert_eq!(echo.verdict, Verdict::OtherInstance);
}

#[tokio::test(flavor = "multi_thread")]
async fn a_lane_without_joints_is_refused_at_serve() {
    let root = ShmRoot::scratch();
    let host = Host::start(HostSettings::new("a", root.clone()));
    let mut descriptor = TestProvider::gripper_descriptor();
    descriptor.capabilities.joints = false;
    let mut options = ServeOptions::new(root.clone(), host.names().clone());
    options.lane = Some(LaneOptions::new("/tmp/never-bound-lane.sock"));
    let error =
        d1fw_ee_provider::serve(Arc::new(TestProvider::with_descriptor(descriptor)), options)
            .await
            .unwrap_err();
    assert!(error.to_string().contains("joints"), "{error}");
}
