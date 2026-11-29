//! `d1-ee-test-provider` as a child process on the direct-link report
//! channel: with `--link <transport>` it publishes simulated reports (the
//! flag `LINK_SIMULATED` set, protocol `sim`) every 20 ms with a
//! descriptor that declares no node id; without it, nothing is published.

use std::{
    process::Command,
    time::{Duration, Instant},
};

use d1fw_ee_harness::{LinkMonitor, ProviderProcess};
use d1fw_ee_provider::{ShmRoot, Transport, link_contract};

fn provider(args: &[&str]) -> Command {
    let mut command = Command::new(env!("CARGO_BIN_EXE_d1-ee-test-provider"));
    command.args(["--side", "a"]).args(args);
    command
}

async fn until_descriptor(monitor: &LinkMonitor) {
    let deadline = Instant::now() + Duration::from_secs(10);
    while monitor.descriptor().is_none() {
        assert!(Instant::now() < deadline, "no descriptor from the child");
        tokio::time::sleep(Duration::from_millis(5)).await;
    }
}

#[tokio::test(flavor = "multi_thread")]
async fn with_link_the_test_provider_publishes_simulated_reports() {
    let root = ShmRoot::scratch();
    let monitor = LinkMonitor::open(&root, "omakase/ee/a").unwrap();
    let process = ProviderProcess::start(provider(&["--link", "ethernet"]), &root);
    until_descriptor(&monitor).await;
    tokio::time::sleep(Duration::from_millis(500)).await;
    let received = monitor.received();
    let status = process.terminate();
    assert!(status.success(), "{status}");

    assert!(monitor.rejected().is_empty(), "{:?}", monitor.rejected());
    assert!(
        received.len() >= 15,
        "{} reports in 500 ms; at 20 ms there are 25",
        received.len()
    );
    let descriptor = monitor.descriptor().unwrap();
    assert_eq!(descriptor.node_id, None);
    for got in &received {
        let report = &got.sample.report;
        assert!(report.simulated, "{report:?}");
        assert_eq!(report.protocol, link_contract::SIM_PROTOCOL);
        assert_eq!(report.transport, Transport::Ethernet);
        assert_eq!(report.driver, descriptor.driver);
        assert_eq!(report.model, descriptor.model);
        assert_eq!(report.version, env!("CARGO_PKG_VERSION"));
    }
}

#[tokio::test(flavor = "multi_thread")]
async fn without_link_the_test_provider_publishes_no_report() {
    let root = ShmRoot::scratch();
    let monitor = LinkMonitor::open(&root, "omakase/ee/a").unwrap();
    let process = ProviderProcess::start(provider(&[]), &root);
    until_descriptor(&monitor).await;
    tokio::time::sleep(Duration::from_millis(300)).await;
    let received = monitor.received();
    let descriptor = monitor.descriptor().unwrap();
    let status = process.terminate();
    assert!(status.success(), "{status}");
    assert!(received.is_empty(), "{received:?}");
    assert!(monitor.rejected().is_empty(), "{:?}", monitor.rejected());
    assert_eq!(descriptor.node_id, Some(7), "the declaration is unchanged");
}
