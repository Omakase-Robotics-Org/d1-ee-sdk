//! The fatal handoff in process: a provider whose `stop()` always fails is
//! given up after six consecutive barrier attempts, and `fatal()` says so.

mod common;

use std::{
    sync::{Arc, atomic::Ordering},
    time::Duration,
};

use common::{RawDaemon, Scripted, names};
use d1fw_ee_provider::{Fatal, FatalPolicy, ServeOptions, ShmRoot, serve, serve_with};

/// A9b-n: with `FatalPolicy::Report`, extra stops sent during the backoff
/// neither shorten it nor add an attempt: `fatal()` resolves with six
/// attempts, and every other `stop()` the provider received is an early or
/// a command stop the test sent.
#[tokio::test(flavor = "multi_thread")]
async fn a9b_n_six_failed_attempts_resolve_fatal_under_report() {
    let root = ShmRoot::scratch();
    let provider = Arc::new(Scripted::default());
    provider.fail_stops.store(u32::MAX, Ordering::SeqCst);
    let handle = serve_with(
        Arc::clone(&provider) as Arc<dyn d1fw_ee_provider::Provider>,
        ServeOptions::new(root.clone(), names()),
        FatalPolicy::Report,
    )
    .await
    .expect("serve");
    let daemon = RawDaemon::open(&root).await;
    let mut sent = 0;
    for _ in 0..3 {
        daemon.raise_stop_generation();
        sent += 1;
        tokio::time::sleep(Duration::from_millis(15)).await;
        // Answered with the provider's failure: it was delivered.
        assert!(daemon.stop_request().await.is_err());
        sent += 1;
    }
    let fatal = tokio::time::timeout(Duration::from_secs(5), handle.fatal())
        .await
        .expect("fatal resolves");
    let Fatal::StopFailed {
        attempts,
        last_error,
    } = fatal
    else {
        panic!("another fatal: {fatal:?}");
    };
    assert_eq!(attempts, 6);
    assert!(last_error.contains("not acknowledged"), "{last_error}");
    tokio::time::sleep(Duration::from_millis(100)).await;
    assert_eq!(
        provider.stop_count() - 6,
        sent,
        "stops besides the barrier's: {:?}",
        provider.calls()
    );
    // Resolved once, it stays resolved.
    assert_eq!(
        tokio::time::timeout(Duration::from_millis(100), handle.fatal())
            .await
            .map(|fatal| matches!(fatal, Fatal::StopFailed { attempts: 6, .. })),
        Ok(true)
    );
}

/// Under `FatalPolicy::Report`, an app that awaits `fatal()` and drops the
/// handle has released the side when the drop returns: a second provider
/// serves the same services at once and answers a stop, which it cannot
/// while the first one serves.
#[tokio::test(flavor = "multi_thread")]
async fn a9b_report_dropping_the_handle_releases_the_services() {
    let root = ShmRoot::scratch();
    let failing = Arc::new(Scripted::default());
    failing.fail_stops.store(u32::MAX, Ordering::SeqCst);
    let handle = serve_with(
        Arc::clone(&failing) as Arc<dyn d1fw_ee_provider::Provider>,
        ServeOptions::new(root.clone(), names()),
        FatalPolicy::Report,
    )
    .await
    .expect("serve");
    let taken = serve(
        Arc::new(Scripted::default()),
        ServeOptions::new(root.clone(), names()),
    )
    .await;
    assert!(
        taken.is_err(),
        "a second provider served a side that is taken"
    );
    let fatal = tokio::time::timeout(Duration::from_secs(5), handle.fatal())
        .await
        .expect("fatal resolves");
    assert!(matches!(fatal, Fatal::StopFailed { attempts: 6, .. }));
    drop(handle);
    let next = Arc::new(Scripted::default());
    let _next = serve_with(
        Arc::clone(&next) as Arc<dyn d1fw_ee_provider::Provider>,
        ServeOptions::new(root.clone(), names()),
        FatalPolicy::Report,
    )
    .await
    .expect("the side is free once the handle is dropped");
    let daemon = RawDaemon::open(&root).await;
    assert_eq!(daemon.stop().await, Ok(()));
    assert!(next.stop_count() > 0);
}

/// `fatal()` stays pending while the provider serves.
#[tokio::test(flavor = "multi_thread")]
async fn fatal_is_pending_while_stops_succeed() {
    let root = ShmRoot::scratch();
    let handle = serve_with(
        Arc::new(Scripted::default()),
        ServeOptions::new(root.clone(), names()),
        FatalPolicy::Report,
    )
    .await
    .expect("serve");
    let daemon = RawDaemon::open(&root).await;
    assert_eq!(daemon.stop().await, Ok(()));
    assert!(
        tokio::time::timeout(Duration::from_millis(400), handle.fatal())
            .await
            .is_err()
    );
}

/// The exit status a fatal ends a process with.
#[test]
fn the_stop_failed_exit_status_is_three() {
    assert_eq!(d1fw_ee_provider::EXIT_STOP_FAILED, 3);
}
