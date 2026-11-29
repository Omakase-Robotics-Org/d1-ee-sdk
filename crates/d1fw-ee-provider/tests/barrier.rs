//! The stop barrier, seen from a raw daemon: no motion call for a command
//! issued before a stop reaches the provider after that stop, every motion
//! call in flight at a stop is followed by a successful `stop()` before the
//! next motion call, and a failing `stop()` lets no motion through.

mod common;

use std::{
    sync::{Arc, atomic::Ordering},
    time::{Duration, Instant},
};

use common::{Call, RawDaemon, Scripted, names, position_from};
use d1fw_ee_provider::{ErrorKind, ServeOptions, ShmRoot, contract::clock, serve};

const WAIT: Duration = Duration::from_secs(5);

/// What a test holds while it runs: the provider's handle and the scratch
/// root, whose drop removes the services' segments.
struct Serving {
    _handle: d1fw_ee_provider::ProviderHandle,
    _root: d1fw_ee_provider::contract::root::ScratchRoot,
}

/// A served [`Scripted`] provider, the raw daemon on its services, and the
/// provider's first motion delivered (so the start of serving is behind).
async fn served() -> (Arc<Scripted>, RawDaemon, Serving) {
    let root = ShmRoot::scratch();
    let provider = Arc::new(Scripted::default());
    let handle = serve(
        Arc::clone(&provider) as Arc<dyn d1fw_ee_provider::Provider>,
        ServeOptions::new(root.clone(), names()),
    )
    .await
    .expect("serve");
    let daemon = RawDaemon::open(&root).await;
    daemon.joints(0.9);
    provider
        .until("the first target", WAIT, |calls| {
            calls.contains(&Call::JointsEnd(0.9))
        })
        .await;
    (
        provider,
        daemon,
        Serving {
            _handle: handle,
            _root: root,
        },
    )
}

/// A successful `stop()` began after index `after` and ended before index
/// `before` of `calls`.
fn successful_stop_between(calls: &[Call], after: usize, before: usize) -> bool {
    calls[after..before].iter().any(|call| {
        let Call::StopBegin(n) = call else {
            return false;
        };
        calls[after..before].contains(&Call::StopEnd(*n, true))
    })
}

/// A1: a target waiting for the provider when the stop arrives is never
/// delivered; the first target after the stop is.
#[tokio::test(flavor = "multi_thread")]
async fn a1_a_target_pending_at_stop_is_never_delivered() {
    let (provider, daemon, _handle) = served().await;
    provider.hold_next_motion();
    daemon.joints(0.1);
    provider
        .until("0.1 in flight", WAIT, |calls| {
            calls.contains(&Call::JointsBegin(0.1))
        })
        .await;
    daemon.joints(0.2);
    tokio::time::sleep(Duration::from_millis(30)).await;
    assert_eq!(daemon.stop().await, Ok(()));
    provider.release();
    tokio::time::sleep(Duration::from_millis(100)).await;
    daemon.joints(0.3);
    provider
        .until("0.3 delivered", WAIT, |calls| {
            calls.contains(&Call::JointsEnd(0.3))
        })
        .await;
    let calls = provider.calls();
    assert!(
        !calls.contains(&Call::JointsBegin(0.2)),
        "the target pending at the stop was delivered: {calls:?}"
    );
}

/// A2: a `joints` call in flight at the stop is followed, once it returns,
/// by a successful `stop()` before the next motion call.
#[tokio::test(flavor = "multi_thread")]
async fn a2_joints_in_flight_is_followed_by_a_stop_before_the_next_motion() {
    let (provider, daemon, _handle) = served().await;
    provider.hold_next_motion();
    daemon.joints(0.1);
    provider
        .until("0.1 in flight", WAIT, |calls| {
            calls.contains(&Call::JointsBegin(0.1))
        })
        .await;
    assert_eq!(daemon.stop().await, Ok(()));
    tokio::time::sleep(Duration::from_millis(30)).await;
    provider.release();
    tokio::time::sleep(Duration::from_millis(50)).await;
    daemon.joints(0.3);
    provider
        .until("0.3 delivered", WAIT, |calls| {
            calls.contains(&Call::JointsBegin(0.3))
        })
        .await;
    let calls = provider.calls();
    let returned = position_from(&calls, 0, |call| *call == Call::JointsEnd(0.1)).unwrap();
    let next = position_from(&calls, returned, Call::is_motion_begin).unwrap();
    assert!(
        successful_stop_between(&calls, returned, next),
        "no stop between the in-flight call's return and the next motion: {calls:?}"
    );
}

/// A3: a target issued before the stop but read after it (in the same port
/// pass or later) is dropped by its issue stamp.
#[tokio::test(flavor = "multi_thread")]
async fn a3_a_target_issued_before_the_stop_is_dropped() {
    let (provider, daemon, _handle) = served().await;
    let issued = clock::monotonic_ns();
    tokio::time::sleep(Duration::from_millis(5)).await;
    daemon.raise_stop_generation();
    daemon.joints_stamped(0.4, issued);
    tokio::time::sleep(Duration::from_millis(150)).await;
    daemon.joints(0.5);
    provider
        .until("0.5 delivered", WAIT, |calls| {
            calls.contains(&Call::JointsEnd(0.5))
        })
        .await;
    let calls = provider.calls();
    assert!(
        !calls.contains(&Call::JointsBegin(0.4)),
        "a target issued before the stop was delivered: {calls:?}"
    );
}

/// A4: a target issued after the stop is delivered only after a `stop()`
/// that began after the stop event has returned.
#[tokio::test(flavor = "multi_thread")]
async fn a4_a_target_after_the_stop_waits_for_the_barrier_stop() {
    let (provider, daemon, _handle) = served().await;
    provider.stop_ms.store(200, Ordering::SeqCst);
    let mark = Instant::now();
    daemon.raise_stop_generation();
    tokio::time::sleep(Duration::from_millis(20)).await;
    daemon.joints(0.6);
    provider
        .until("0.6 delivered", WAIT, |calls| {
            calls.contains(&Call::JointsBegin(0.6))
        })
        .await;
    let calls = provider.calls_since(mark);
    let delivered = position_from(&calls, 0, |call| *call == Call::JointsBegin(0.6)).unwrap();
    assert!(
        successful_stop_between(&calls, 0, delivered),
        "the target was delivered before any stop after the event returned: {calls:?}"
    );
}

/// A5: a `set` in flight at the stop is followed by a successful `stop()`
/// before the next motion call.
#[tokio::test(flavor = "multi_thread")]
async fn a5_set_in_flight_is_followed_by_a_stop_before_the_next_motion() {
    let (provider, daemon, _handle) = served().await;
    provider.hold_next_motion();
    let (outcome, ()) = tokio::join!(daemon.set(0.25), async {
        provider
            .until("the set in flight", WAIT, |calls| {
                calls.contains(&Call::SetBegin(0.25))
            })
            .await;
        daemon.raise_stop_generation();
        tokio::time::sleep(Duration::from_millis(30)).await;
        provider.release();
    });
    assert_eq!(outcome, Ok(()));
    tokio::time::sleep(Duration::from_millis(50)).await;
    daemon.joints(0.7);
    provider
        .until("0.7 delivered", WAIT, |calls| {
            calls.contains(&Call::JointsBegin(0.7))
        })
        .await;
    let calls = provider.calls();
    let returned = position_from(&calls, 0, |call| *call == Call::SetEnd(0.25)).unwrap();
    let next = position_from(&calls, returned, Call::is_motion_begin).unwrap();
    assert!(
        successful_stop_between(&calls, returned, next),
        "no stop between the set's return and the next motion: {calls:?}"
    );
}

/// A6: two stops while a motion call is in flight are covered by one
/// barrier stop, a third during that barrier stop by one more; no motion
/// between, and no stop after the first post-stop target. Each step waits
/// for the call it depends on; the barrier stop is held while the third
/// stop is raised.
#[tokio::test(flavor = "multi_thread")]
async fn a6_stops_raised_together_take_exactly_the_needed_barrier_stops() {
    let (provider, daemon, _handle) = served().await;
    let before = provider.stop_count();
    let begun = Scripted::stops_begun(&provider.calls());
    let ended = Scripted::stops_ended_ok(&provider.calls());
    provider.hold_next_motion();
    daemon.joints(0.1);
    provider
        .until("0.1 in flight", WAIT, |calls| {
            calls.contains(&Call::JointsBegin(0.1))
        })
        .await;
    let mark = Instant::now();
    for raised in 1..=2 {
        daemon.raise_stop_generation();
        provider
            .until("an early stop", WAIT, |calls| {
                Scripted::stops_ended_ok(calls) == ended + raised
            })
            .await;
    }
    // Released: the call returns and the barrier stop begins, and is held.
    provider.hold_next_stop();
    provider.release();
    provider
        .until("the first barrier stop", WAIT, |calls| {
            calls.contains(&Call::JointsEnd(0.1)) && Scripted::stops_begun(calls) == begun + 3
        })
        .await;
    daemon.raise_stop_generation();
    provider
        .until("the third early stop", WAIT, |calls| {
            Scripted::stops_ended_ok(calls) == ended + 3
        })
        .await;
    provider.release_stop();
    provider
        .until("the second barrier stop", WAIT, |calls| {
            Scripted::stops_ended_ok(calls) == ended + 5
        })
        .await;
    daemon.joints(0.8);
    provider
        .until("0.8 delivered", WAIT, |calls| {
            calls.contains(&Call::JointsEnd(0.8))
        })
        .await;
    // A window in which an extra stop would show; a correct runtime makes
    // none, so its length cannot fail the test.
    tokio::time::sleep(Duration::from_millis(300)).await;
    let calls = provider.calls_since(mark);
    // Three early stops (one per raised generation) and two barrier stops.
    assert_eq!(
        provider.stop_count() - before,
        5,
        "stops after the in-flight call: {calls:?}"
    );
    let delivered = position_from(&calls, 0, |call| *call == Call::JointsBegin(0.8)).unwrap();
    assert!(
        !calls[..delivered].iter().any(Call::is_motion_begin),
        "motion between the stops: {calls:?}"
    );
    assert!(
        !calls[delivered..]
            .iter()
            .any(|call| matches!(call, Call::StopBegin(_))),
        "a stop after the first post-stop target: {calls:?}"
    );
}

/// A7: a motion call blocked for 2 s (longer than any bound the runtime
/// had) holds every later motion back until it returns; then a stop, then
/// the newer target.
#[tokio::test(flavor = "multi_thread")]
async fn a7_a_two_second_call_holds_motion_until_it_returns_then_stops() {
    for set in [false, true] {
        let (provider, daemon, _handle) = served().await;
        provider.motion_ms.store(2000, Ordering::SeqCst);
        let (outcome, ()) = tokio::join!(
            async {
                if set {
                    daemon.set(0.25).await
                } else {
                    daemon.joints(0.1);
                    Ok(())
                }
            },
            async {
                tokio::time::sleep(Duration::from_millis(500)).await;
                daemon.raise_stop_generation();
                tokio::time::sleep(Duration::from_millis(500)).await;
                provider.motion_ms.store(0, Ordering::SeqCst);
                daemon.joints(0.6);
            }
        );
        assert_eq!(outcome, Ok(()));
        provider
            .until("0.6 delivered", WAIT, |calls| {
                calls.contains(&Call::JointsEnd(0.6))
            })
            .await;
        let calls = provider.calls();
        let slow_end = if set {
            Call::SetEnd(0.25)
        } else {
            Call::JointsEnd(0.1)
        };
        let returned = position_from(&calls, 0, |call| *call == slow_end).unwrap();
        let newer = position_from(&calls, 0, |call| *call == Call::JointsBegin(0.6)).unwrap();
        assert!(
            newer > returned,
            "motion before the blocked call returned (set {set}): {calls:?}"
        );
        assert!(
            successful_stop_between(&calls, returned, newer),
            "no stop between the blocked call and the newer target (set {set}): {calls:?}"
        );
    }
}

/// A8: a motion call that never returns: no motion is dispatched again, the
/// watchdog fault is published, the early stop is still delivered, `set`
/// is refused, and targets issued during the fault are never delivered.
#[tokio::test(flavor = "multi_thread")]
async fn a8_a_call_that_never_returns_suppresses_motion_and_raises_the_watchdog_fault() {
    let (provider, daemon, _handle) = served().await;
    provider.hold_next_motion();
    daemon.joints(0.1);
    provider
        .until("0.1 in flight", WAIT, |calls| {
            calls.contains(&Call::JointsBegin(0.1))
        })
        .await;
    let stops = provider.stop_count();
    daemon.raise_stop_generation();
    provider
        .until("the early stop", WAIT, |calls| {
            calls
                .iter()
                .filter(|call| matches!(call, Call::StopBegin(_)))
                .count()
                > stops as usize
        })
        .await;
    let fault = daemon
        .until_fault("the watchdog fault", Duration::from_secs(5), |fault| {
            fault
                .as_deref()
                .is_some_and(|fault| fault.starts_with("provider call outlived a stop by"))
        })
        .await;
    assert!(fault.is_some());
    daemon.joints(0.2);
    let refused = daemon.set(0.5).await;
    assert_eq!(
        refused.as_ref().map_err(|error| error.kind),
        Err(ErrorKind::Refused),
        "a set during the watchdog fault: {refused:?}"
    );
    tokio::time::sleep(Duration::from_millis(200)).await;
    let calls = provider.calls();
    let in_flight = position_from(&calls, 0, |call| *call == Call::JointsBegin(0.1)).unwrap();
    assert!(
        !calls[in_flight + 1..].iter().any(Call::is_motion_begin),
        "motion while a call is in flight past a stop: {calls:?}"
    );
    // Released: the barrier stop runs; the target issued during the fault
    // stays undelivered, a newer one is delivered.
    provider.release();
    daemon
        .until_fault("the fault cleared", WAIT, Option::is_none)
        .await;
    daemon.joints(0.3);
    provider
        .until("0.3 delivered", WAIT, |calls| {
            calls.contains(&Call::JointsEnd(0.3))
        })
        .await;
    assert!(!provider.calls().contains(&Call::JointsBegin(0.2)));
}

/// A9: a motion call in flight at the stop; the barrier `stop()` fails
/// twice, then succeeds. No motion between the failure and the success;
/// the fault `stop-failed` is published, then cleared; targets issued
/// during the fault are not delivered, the one after the success is.
#[tokio::test(flavor = "multi_thread")]
async fn a9_a_failing_barrier_stop_lets_no_motion_through_until_one_succeeds() {
    for set in [false, true] {
        let (provider, daemon, _handle) = served().await;
        provider.hold_next_motion();
        let (outcome, ()) = tokio::join!(
            async {
                if set {
                    daemon.set(0.25).await
                } else {
                    daemon.joints(0.1);
                    Ok(())
                }
            },
            async {
                let begin = if set {
                    Call::SetBegin(0.25)
                } else {
                    Call::JointsBegin(0.1)
                };
                provider
                    .until("the call in flight", WAIT, |calls| calls.contains(&begin))
                    .await;
                daemon.raise_stop_generation();
                tokio::time::sleep(Duration::from_millis(30)).await;
                // The early stop has succeeded; the barrier's first two fail.
                provider.fail_stops.store(2, Ordering::SeqCst);
                provider.release();
            }
        );
        assert_eq!(outcome, Ok(()));
        let fault = daemon
            .until_fault("stop-failed", WAIT, |fault| {
                fault
                    .as_deref()
                    .is_some_and(|fault| fault.starts_with("stop-failed"))
            })
            .await;
        assert!(fault.is_some());
        daemon.joints(0.2);
        let refused = daemon.set(0.5).await;
        assert!(refused.is_err(), "a set during stop-failed: {refused:?}");
        daemon
            .until_fault("stop-failed cleared", WAIT, Option::is_none)
            .await;
        daemon.joints(0.3);
        provider
            .until("0.3 delivered", WAIT, |calls| {
                calls.contains(&Call::JointsEnd(0.3))
            })
            .await;
        let calls = provider.calls();
        assert!(
            !calls.contains(&Call::JointsBegin(0.2)) && !calls.contains(&Call::SetBegin(0.5)),
            "a command issued during the fault was delivered (set {set}): {calls:?}"
        );
        let failed = position_from(&calls, 0, |call| matches!(call, Call::StopEnd(_, false)))
            .expect("a failed stop");
        let succeeded = position_from(&calls, failed, |call| {
            matches!(call, Call::StopEnd(_, true))
        })
        .expect("a successful stop after the failures");
        assert_eq!(
            calls
                .iter()
                .filter(|call| matches!(call, Call::StopEnd(_, false)))
                .count(),
            2
        );
        assert!(
            !calls[failed..succeeded].iter().any(Call::is_motion_begin),
            "motion between the failed and the successful stop (set {set}): {calls:?}"
        );
    }
}

/// Wait until the monotonic clock is past `mono_ns`.
async fn until_past(mono_ns: u64) {
    while clock::monotonic_ns() <= mono_ns {
        tokio::time::sleep(Duration::from_millis(2)).await;
    }
}

/// A10: a `set` accepted before its start deadline, which passes while it
/// waits for the barrier, is answered `stale_target` and never reaches the
/// provider; a fresh `set` runs after the barrier's successful `stop()`.
/// Run twice: waiting for the start stop of a fresh runtime (held), and for
/// the barrier stop after a stop event (a motion call in flight holds it).
#[tokio::test(flavor = "multi_thread")]
async fn a10_a_set_whose_deadline_passes_at_the_barrier_is_stale() {
    let deadline_ms = 200;
    let expired = "the request passed its start deadline while the stop barrier settled";

    // The start stop of a fresh runtime, held until the deadline passed.
    let root = ShmRoot::scratch();
    let provider = Arc::new(Scripted::default());
    provider.hold_next_stop();
    let handle = serve(
        Arc::clone(&provider) as Arc<dyn d1fw_ee_provider::Provider>,
        ServeOptions::new(root.clone(), names()),
    )
    .await
    .expect("serve");
    let daemon = RawDaemon::open(&root).await;
    assert_eq!(provider.calls(), vec![Call::StopBegin(1)]);
    let start_by = clock::monotonic_ns() + deadline_ms * 1_000_000;
    let (outcome, ()) = tokio::join!(daemon.set_by(0.4, start_by), async {
        until_past(start_by).await;
        provider.release_stop();
    });
    let error = outcome.expect_err("the set is stale");
    assert_eq!(error.kind, ErrorKind::StaleTarget, "{error:?}");
    assert_eq!(error.message, expired);
    assert_eq!(daemon.set(0.6).await, Ok(()));
    assert_eq!(
        provider.calls(),
        vec![
            Call::StopBegin(1),
            Call::StopEnd(1, true),
            Call::SetBegin(0.6),
            Call::SetEnd(0.6),
        ],
        "only the fresh set reached the provider, after the start stop"
    );
    drop(daemon);
    drop(handle);

    // A stop event while a `joints` call is in flight: the barrier stop
    // waits for that call, which returns only after the deadline passed.
    let (provider, daemon, _handle) = served().await;
    provider.hold_next_motion();
    daemon.joints(0.1);
    provider
        .until("0.1 in flight", WAIT, |calls| {
            calls.contains(&Call::JointsBegin(0.1))
        })
        .await;
    let begun = Scripted::stops_begun(&provider.calls());
    daemon.raise_stop_generation();
    // The early stop shows the raised generation was taken, so the set is
    // accepted in the new epoch and waits for the barrier.
    provider
        .until("the early stop", WAIT, |calls| {
            Scripted::stops_begun(calls) > begun
        })
        .await;
    let start_by = clock::monotonic_ns() + deadline_ms * 1_000_000;
    let (outcome, ()) = tokio::join!(daemon.set_by(0.4, start_by), async {
        until_past(start_by).await;
        provider.release();
    });
    let error = outcome.expect_err("the set is stale");
    assert_eq!(error.kind, ErrorKind::StaleTarget, "{error:?}");
    assert_eq!(error.message, expired);
    assert_eq!(daemon.set(0.6).await, Ok(()));
    let calls = provider.calls();
    assert!(
        !calls.contains(&Call::SetBegin(0.4)),
        "the expired set reached the provider: {calls:?}"
    );
    let returned = position_from(&calls, 0, |call| *call == Call::JointsEnd(0.1)).unwrap();
    let fresh = position_from(&calls, 0, |call| *call == Call::SetBegin(0.6)).unwrap();
    assert!(
        successful_stop_between(&calls, returned, fresh),
        "no stop between the held call and the fresh set: {calls:?}"
    );
}
