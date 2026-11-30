//! The windows of both contracts decided by an injected clock
//! (`HostSettings::clock`, `FlangeOptions::clock`, `ServeOptions::clock`)
//! rather than by how much real time passed: the relay's tx age limit, the
//! flange channel's flush wait, and the host's provider-heartbeat window.
//! Each test lets real time pass that would run the window out on
//! `CLOCK_MONOTONIC` and shows it does not, then moves the injected clock
//! and shows it does.

use std::{
    sync::{Arc, Mutex},
    time::{Duration, Instant},
};

use d1fw_canfd::{CanFdBus, CanFdError, CanFdFrame};
use d1fw_ee_harness::{Host, HostSettings, Recorder};
use d1fw_ee_provider::{
    FlangeBus, FlangeError, FlangeNames, FlangeOptions, Frame, ServeOptions, ShmRoot,
    TestProvider, TxKind,
    contract::{
        clock::{Clock, ManualClock},
        flange,
    },
};

const WAIT: Duration = Duration::from_secs(10);

/// A channel that answers nothing and records nothing.
#[derive(Default)]
struct Silent {
    sent: Mutex<usize>,
}

impl CanFdBus for Silent {
    fn send(&self, _frame: &CanFdFrame) -> Result<(), CanFdError> {
        *self.sent.lock().unwrap() += 1;
        Ok(())
    }

    fn recv(&self, timeout: Duration) -> Result<Option<CanFdFrame>, CanFdError> {
        std::thread::sleep(timeout.min(Duration::from_millis(1)));
        Ok(None)
    }

    fn close(&self) {}
}

fn host_on(root: &ShmRoot, clock: Clock, channel: Arc<dyn CanFdBus>) -> Host {
    let mut settings = HostSettings::new("a", root.clone());
    settings.clock = clock;
    Host::start_with_flange_channel(settings, channel)
}

fn flange_on(root: &ShmRoot, clock: Clock) -> Arc<FlangeBus> {
    let mut options = FlangeOptions::new(
        root.clone(),
        FlangeNames::new(&flange::default_base("a")).unwrap(),
    );
    options.clock = clock;
    Arc::new(FlangeBus::open(options).expect("open the flange"))
}

async fn admitted(bus: &Arc<FlangeBus>) {
    let waiting = Arc::clone(bus);
    tokio::task::spawn_blocking(move || waiting.wait_admitted(WAIT))
        .await
        .unwrap()
        .expect("admitted");
}

async fn send_and_flush(bus: &Arc<FlangeBus>) {
    let bus = Arc::clone(bus);
    tokio::task::spawn_blocking(move || {
        bus.send(&Frame::standard(0x10, vec![1, 2]), TxKind::Motion)
            .expect("published");
        bus.flush(Duration::from_secs(1)).expect("taken");
    })
    .await
    .unwrap();
}

/// How many tx frames the relay has refused as stale, from its newest
/// status as the provider sees it.
async fn refused_stale(bus: &Arc<FlangeBus>) -> u64 {
    tokio::time::sleep(Duration::from_millis(250)).await;
    bus.status().expect("a status").counters.tx_refused_stale
}

/// The relay judges a tx frame's age on its own clock against the stamp the
/// provider put on it with the provider's clock: 50 ms apart it passes,
/// 150 ms apart (beyond the contract's 100 ms) it is refused as stale, with
/// next to no real time between the stamp and the judgement in either case.
#[tokio::test(flavor = "multi_thread")]
async fn the_relay_refuses_a_frame_stale_on_its_clock_not_on_the_real_one() {
    for (ahead_ms, refused) in [(50, 0), (150, 1)] {
        let root = ShmRoot::scratch();
        let provider_clock = ManualClock::default();
        let relay_clock = ManualClock::new(provider_clock.now_ns() + ahead_ms * 1_000_000);
        let recorder = Recorder::new(Silent::default());
        let _host = host_on(&root, relay_clock.clock(), Arc::new(recorder.clone()));
        let bus = flange_on(&root, provider_clock.clock());
        admitted(&bus).await;
        send_and_flush(&bus).await;
        assert_eq!(
            refused_stale(&bus).await,
            refused,
            "a frame stamped {ahead_ms} ms behind the relay's clock"
        );
        assert_eq!(recorder.take().len(), usize::from(refused == 0));
    }
}

/// On one shared injected clock, real time a stale frame would need on
/// `CLOCK_MONOTONIC` (200 ms between two frames, each taken at once) changes
/// nothing: both pass.
#[tokio::test(flavor = "multi_thread")]
async fn real_time_does_not_age_a_frame_on_an_injected_clock() {
    let root = ShmRoot::scratch();
    let clock = ManualClock::default();
    let recorder = Recorder::new(Silent::default());
    let _host = host_on(&root, clock.clock(), Arc::new(recorder.clone()));
    let bus = flange_on(&root, clock.clock());
    admitted(&bus).await;
    send_and_flush(&bus).await;
    tokio::time::sleep(Duration::from_millis(200)).await;
    send_and_flush(&bus).await;
    assert_eq!(refused_stale(&bus).await, 0);
    assert_eq!(recorder.take().len(), 2);
}

/// A flush the relay never answers (the relay is gone) waits out its
/// 100 ms on the injected clock, not on the real one: 300 ms of real time
/// pass with the clock still, and only moving the clock 100 ms ends it as
/// `Busy`.
#[tokio::test(flavor = "multi_thread")]
async fn a_flush_runs_out_on_the_injected_clock() {
    let root = ShmRoot::scratch();
    let clock = ManualClock::default();
    let host = host_on(&root, clock.clock(), Arc::new(Silent::default()));
    let bus = flange_on(&root, clock.clock());
    admitted(&bus).await;
    drop(host);
    let mover = {
        let clock = clock.clone();
        std::thread::spawn(move || {
            std::thread::sleep(Duration::from_millis(300));
            clock.advance(Duration::from_millis(100));
        })
    };
    let started = Instant::now();
    let flushed = {
        let bus = Arc::clone(&bus);
        tokio::task::spawn_blocking(move || {
            bus.send(&Frame::standard(0x10, vec![1]), TxKind::Motion)
                .expect("published: the relay's newest status is still fresh on the clock");
            bus.flush(Duration::from_millis(100))
        })
        .await
        .unwrap()
    };
    mover.join().unwrap();
    assert!(
        matches!(flushed, Err(FlangeError::Busy(_))),
        "the flush ends Busy: {flushed:?}"
    );
    assert!(
        started.elapsed() >= Duration::from_millis(300),
        "the flush waited for the clock, not {:?} of real time",
        started.elapsed()
    );
}

/// The host judges the provider's heartbeat on its clock: with the provider
/// gone, a second of real time (twice the 500 ms window) leaves the side
/// available while the clock stands, and moving the clock 600 ms makes it
/// unavailable for the heartbeat.
#[tokio::test(flavor = "multi_thread")]
async fn a_heartbeat_runs_out_on_the_injected_clock() {
    let root = ShmRoot::scratch();
    let clock = ManualClock::default();
    let mut settings = HostSettings::new("a", root.clone());
    settings.clock = clock.clock();
    let host = Host::start(settings);
    let mut options = ServeOptions::new(root.clone(), host.names().clone());
    options.clock = clock.clock();
    let handle = d1fw_ee_provider::serve(Arc::new(TestProvider::default()), options)
        .await
        .expect("serve the test provider");
    host.until_available(WAIT).await;

    drop(handle);
    tokio::time::sleep(Duration::from_secs(1)).await;
    assert!(
        host.available(),
        "still available on the clock: {:?}",
        host.unavailable_reason()
    );

    clock.advance(Duration::from_millis(600));
    assert!(!host.available());
    let reason = host.unavailable_reason().unwrap_or_default();
    assert!(reason.contains("heartbeat for 600 ms"), "{reason}");
}
