//! The direct-link conformance run (`conformance::link`) against providers
//! served in process over a mock device: one that counts only newer device
//! frames conforms; one that counts on a timer, counts repeated frames,
//! reports another identity, declares a node id, or does not keep publishing
//! while the device is frozen or repeating is refused.

use std::{
    sync::{
        Arc,
        atomic::{AtomicBool, AtomicU8, AtomicU64, Ordering},
    },
    time::Duration,
};

use async_trait::async_trait;
use d1fw_ee_harness::{
    LinkMonitor,
    conformance::{self, LinkDevice, LinkExpectation, LinkIdentity},
};
use d1fw_ee_manifest::ProviderManifest;
use d1fw_ee_provider::{
    Descriptor, LinkReport, Provider, ProviderError, ProviderHandle, ServeOptions, ServiceNames,
    SetCommand, ShmRoot, State, TestProvider, Transport, contract::clock, serve,
};

const BASE: &str = "vendor/ee/direct";

fn identity() -> LinkIdentity {
    LinkIdentity {
        provider: "vendor.test-hand".to_owned(),
        version: "0.4.0".to_owned(),
        driver: "test-gripper".to_owned(),
        model: "test/one-joint".to_owned(),
        transport: Transport::UsbSerial,
    }
}

/// How the provider counts device frames into `readings`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum Counting {
    /// One per frame newer than the previous counted one (the rule).
    NewerFrames,
    /// One per frame received, repeated ones included.
    EveryFrame,
    /// One per report, whatever the device does.
    Timer,
}

const STREAM: u8 = 0;
const FREEZE: u8 = 1;
const REPEAT: u8 = 2;

/// The mock device's mode and the time it was entered, shared by the device
/// and the provider serving it.
struct Mode {
    mode: AtomicU8,
    since_ns: AtomicU64,
}

impl Mode {
    fn set(&self, mode: u8) {
        self.since_ns.store(clock::monotonic_ns(), Ordering::SeqCst);
        self.mode.store(mode, Ordering::SeqCst);
    }
}

/// A device that sends a frame every 5 ms while streaming (each with the
/// next device sequence), nothing while frozen, and its newest frame again
/// while repeating.
struct MockDevice {
    mode: Arc<Mode>,
}

impl LinkDevice for MockDevice {
    fn stream(&self) {
        self.mode.set(STREAM);
    }
    fn freeze(&self) {
        self.mode.set(FREEZE);
    }
    fn repeat(&self) {
        self.mode.set(REPEAT);
    }
}

/// When the provider returns a report from `link_report()`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum Publishing {
    /// Every call (the rule).
    Always,
    /// Never.
    Never,
    /// Only while the device streams.
    WhileStreaming,
    /// While the device streams, and while it is frozen or repeating only
    /// outside a 150 ms hole starting 100 ms after the mode was entered.
    WithAHole,
    /// While the device streams, and while it is frozen or repeating only
    /// for the first 250 ms after the mode was entered.
    StopsMidPhase,
    /// While the device streams, and while it is frozen or repeating on
    /// every fourth call only (every 80 ms).
    Sparse,
}

struct Hand {
    counting: Counting,
    publishing: Publishing,
    mode: Arc<Mode>,
    report: LinkReport,
    node_id: Option<u16>,
    last_seq: AtomicU64,
    readings: AtomicU64,
    last_ns: AtomicU64,
    started: AtomicBool,
    calls: AtomicU64,
}

impl Hand {
    fn new(counting: Counting) -> Self {
        let identity = identity();
        Self {
            counting,
            publishing: Publishing::Always,
            mode: Arc::new(Mode {
                mode: AtomicU8::new(FREEZE),
                since_ns: AtomicU64::new(0),
            }),
            report: LinkReport {
                transport: identity.transport,
                protocol: "rs485".to_owned(),
                provider: identity.provider,
                version: identity.version,
                driver: identity.driver,
                model: identity.model,
                readings: 0,
                last_reading_mono_ns: 0,
                simulated: false,
            },
            node_id: None,
            last_seq: AtomicU64::new(0),
            readings: AtomicU64::new(0),
            last_ns: AtomicU64::new(0),
            started: AtomicBool::new(false),
            calls: AtomicU64::new(0),
        }
    }

    fn publishing(counting: Counting, publishing: Publishing) -> Self {
        Self {
            publishing,
            ..Self::new(counting)
        }
    }

    /// Milliseconds since the device entered its mode.
    fn mode_ms(&self) -> u64 {
        clock::monotonic_ns().saturating_sub(self.mode.since_ns.load(Ordering::SeqCst)) / 1_000_000
    }

    fn publishes_now(&self) -> bool {
        let streaming = self.mode.mode.load(Ordering::SeqCst) == STREAM;
        match self.publishing {
            Publishing::Always => true,
            Publishing::Never => false,
            Publishing::WhileStreaming => streaming,
            Publishing::WithAHole => streaming || !(100..250).contains(&self.mode_ms()),
            Publishing::StopsMidPhase => streaming || self.mode_ms() < 250,
            Publishing::Sparse => {
                streaming || self.calls.fetch_add(1, Ordering::SeqCst).is_multiple_of(4)
            }
        }
    }

    fn frame(&self, seq: u64) {
        let counted = match self.counting {
            Counting::NewerFrames => self.last_seq.fetch_max(seq, Ordering::SeqCst) < seq,
            Counting::EveryFrame => true,
            Counting::Timer => false,
        };
        if counted {
            self.last_ns.store(clock::monotonic_ns(), Ordering::SeqCst);
            self.readings.fetch_add(1, Ordering::SeqCst);
        }
    }
}

#[async_trait]
impl Provider for Hand {
    fn descriptor(&self) -> Descriptor {
        Descriptor {
            node_id: self.node_id,
            driver: self.report.driver.clone(),
            model: self.report.model.clone(),
            ..TestProvider::gripper_descriptor()
        }
    }
    async fn set(&self, _command: SetCommand) -> Result<(), ProviderError> {
        Ok(())
    }
    async fn joints(&self, _targets: Vec<f64>, _timestamp_us: u64) -> Result<(), ProviderError> {
        Ok(())
    }
    async fn read(&self) -> Result<State, ProviderError> {
        Ok(State::default())
    }
    async fn stop(&self) -> Result<(), ProviderError> {
        Ok(())
    }
    fn link_report(&self) -> Option<LinkReport> {
        if !self.publishes_now() {
            return None;
        }
        if self.counting == Counting::Timer && self.started.load(Ordering::SeqCst) {
            self.last_ns.store(clock::monotonic_ns(), Ordering::SeqCst);
            self.readings.fetch_add(1, Ordering::SeqCst);
        }
        Some(LinkReport {
            readings: self.readings.load(Ordering::SeqCst),
            last_reading_mono_ns: self.last_ns.load(Ordering::SeqCst),
            ..self.report.clone()
        })
    }
}

/// `hand` served on a scratch root with its mock device running, and the
/// daemon side's monitor of its link reports.
struct Rig {
    device: Arc<MockDevice>,
    monitor: LinkMonitor,
    _feed: tokio::task::JoinHandle<()>,
    _handle: ProviderHandle,
    _root: d1fw_ee_provider::contract::root::ScratchRoot,
}

async fn rig(hand: Hand) -> Rig {
    let root = ShmRoot::scratch();
    let hand = Arc::new(hand);
    hand.started.store(true, Ordering::SeqCst);
    let device = Arc::new(MockDevice {
        mode: Arc::clone(&hand.mode),
    });
    let feed = {
        let device = Arc::clone(&device);
        let hand = Arc::clone(&hand);
        tokio::spawn(async move {
            let mut seq = 0_u64;
            let mut interval = tokio::time::interval(Duration::from_millis(5));
            loop {
                interval.tick().await;
                match device.mode.mode.load(Ordering::SeqCst) {
                    STREAM => {
                        seq += 1;
                        hand.frame(seq);
                    }
                    REPEAT if seq > 0 => hand.frame(seq),
                    _ => {}
                }
            }
        })
    };
    let handle = serve(
        hand,
        ServeOptions::new(root.clone(), ServiceNames::new(BASE).unwrap()),
    )
    .await
    .unwrap();
    let monitor = LinkMonitor::open(&root, BASE).unwrap();
    Rig {
        device,
        monitor,
        _feed: feed,
        _handle: handle,
        _root: root,
    }
}

fn expect(simulated: bool) -> LinkExpectation {
    LinkExpectation {
        identity: identity(),
        simulated,
    }
}

#[tokio::test(flavor = "multi_thread")]
async fn a_provider_counting_newer_device_frames_conforms() {
    let rig = rig(Hand::new(Counting::NewerFrames)).await;
    let run = conformance::link(&rig.monitor, &expect(false), rig.device.as_ref())
        .await
        .expect("conforms");
    assert!(
        run.proofs >= 2 * d1fw_ee_provider::link_contract::ACQUIRE_PROOFS as usize,
        "{run:?}"
    );
    assert!(rig.monitor.rejected().is_empty());
}

/// A driver and a model of 64 bytes, the descriptor's and the manifest's
/// limit, are carried whole and the side is proven present.
#[tokio::test(flavor = "multi_thread")]
async fn a_64_byte_driver_and_model_are_carried_and_proven_present() {
    let driver = format!("d{}", "r".repeat(63));
    let model = format!("vendor/{}", "m".repeat(57));
    assert_eq!((driver.len(), model.len()), (64, 64));
    let mut hand = Hand::new(Counting::NewerFrames);
    hand.report.driver.clone_from(&driver);
    hand.report.model.clone_from(&model);
    let rig = rig(hand).await;
    let expected = LinkExpectation {
        identity: LinkIdentity {
            driver: driver.clone(),
            model: model.clone(),
            ..identity()
        },
        simulated: false,
    };
    let run = conformance::link(&rig.monitor, &expected, rig.device.as_ref())
        .await
        .expect("a 64-byte driver and model conform");
    assert!(
        run.proofs >= d1fw_ee_provider::link_contract::ACQUIRE_PROOFS as usize,
        "{run:?}"
    );
    let received = rig.monitor.received();
    let last = &received.last().expect("reports").sample.report;
    assert_eq!((&last.driver, &last.model), (&driver, &model));
}

#[tokio::test(flavor = "multi_thread")]
async fn a_provider_counting_on_a_timer_is_refused_once_the_device_freezes() {
    let rig = rig(Hand::new(Counting::Timer)).await;
    let refusal = conformance::link(&rig.monitor, &expect(false), rig.device.as_ref())
        .await
        .expect_err("a counter that advances on a timer");
    assert!(refusal.contains("frozen"), "{refusal}");
}

#[tokio::test(flavor = "multi_thread")]
async fn a_provider_counting_repeated_device_frames_is_refused() {
    let rig = rig(Hand::new(Counting::EveryFrame)).await;
    let refusal = conformance::link(&rig.monitor, &expect(false), rig.device.as_ref())
        .await
        .expect_err("a counter that advances on a repeated frame");
    assert!(refusal.contains("repeat"), "{refusal}");
}

#[tokio::test(flavor = "multi_thread")]
async fn a_provider_that_publishes_no_report_is_refused() {
    let rig = rig(Hand::publishing(Counting::NewerFrames, Publishing::Never)).await;
    let refusal = conformance::link(&rig.monitor, &expect(false), rig.device.as_ref())
        .await
        .expect_err("a provider that publishes nothing");
    assert!(refusal.contains("no link report"), "{refusal}");
}

/// The hold checks judge the reports published while the device is frozen
/// or repeating; a provider that publishes none then gives them nothing to
/// judge and must not pass them.
#[tokio::test(flavor = "multi_thread")]
async fn a_provider_that_stops_publishing_when_the_device_freezes_is_refused() {
    let rig = rig(Hand::publishing(
        Counting::NewerFrames,
        Publishing::WhileStreaming,
    ))
    .await;
    let refusal = conformance::link(&rig.monitor, &expect(false), rig.device.as_ref())
        .await
        .expect_err("a provider silent while the device is frozen");
    assert!(
        refusal.contains("link reports while the device was frozen"),
        "{refusal}"
    );
}

/// A provider that stops publishing 250 ms after the device froze leaves
/// enough reports before that for the count, but none for the last 150 ms
/// of the phase.
#[tokio::test(flavor = "multi_thread")]
async fn a_provider_that_stops_publishing_during_a_hold_phase_is_refused() {
    let rig = rig(Hand::publishing(
        Counting::NewerFrames,
        Publishing::StopsMidPhase,
    ))
    .await;
    let refusal = conformance::link(&rig.monitor, &expect(false), rig.device.as_ref())
        .await
        .expect_err("a provider that stops publishing while the device is frozen");
    assert!(
        refusal.contains("link reports while the device was frozen"),
        "{refusal}"
    );
}

/// A 150 ms hole in the reports while the device is frozen leaves enough
/// reports for the count but breaks the continuity of the phase.
#[tokio::test(flavor = "multi_thread")]
async fn a_provider_that_pauses_publishing_inside_a_hold_phase_is_refused() {
    let rig = rig(Hand::publishing(
        Counting::NewerFrames,
        Publishing::WithAHole,
    ))
    .await;
    let refusal = conformance::link(&rig.monitor, &expect(false), rig.device.as_ref())
        .await
        .expect_err("a provider that pauses while the device is frozen");
    assert!(
        refusal.contains("link reports while the device was frozen"),
        "{refusal}"
    );
}

/// Reports every 80 ms while the device is frozen keep every gap under
/// 100 ms but are fewer than half of one per period.
#[tokio::test(flavor = "multi_thread")]
async fn a_provider_that_publishes_too_rarely_inside_a_hold_phase_is_refused() {
    let rig = rig(Hand::publishing(Counting::NewerFrames, Publishing::Sparse)).await;
    let refusal = conformance::link(&rig.monitor, &expect(false), rig.device.as_ref())
        .await
        .expect_err("a provider that publishes every 80 ms while the device is frozen");
    assert!(
        refusal.contains("link reports while the device was frozen"),
        "{refusal}"
    );
}

#[tokio::test(flavor = "multi_thread")]
async fn a_report_naming_another_driver_than_the_manifest_is_refused() {
    let mut hand = Hand::new(Counting::NewerFrames);
    hand.report.driver = "another-driver".to_owned();
    let rig = rig(hand).await;
    let refusal = conformance::link(&rig.monitor, &expect(false), rig.device.as_ref())
        .await
        .expect_err("a driver other than the manifest's");
    assert!(refusal.contains("driver"), "{refusal}");
}

#[tokio::test(flavor = "multi_thread")]
async fn a_descriptor_with_a_node_id_is_refused() {
    let mut hand = Hand::new(Counting::NewerFrames);
    hand.node_id = Some(7);
    let rig = rig(hand).await;
    let refusal = conformance::link(&rig.monitor, &expect(false), rig.device.as_ref())
        .await
        .expect_err("a direct-link descriptor with a node id");
    assert!(refusal.contains("node_id"), "{refusal}");
}

#[tokio::test(flavor = "multi_thread")]
async fn the_simulated_flag_must_match_the_expectation() {
    let mut hand = Hand::new(Counting::NewerFrames);
    hand.report.simulated = true;
    hand.report.protocol = "sim".to_owned();
    let rig = rig(hand).await;
    let refusal = conformance::link(&rig.monitor, &expect(false), rig.device.as_ref())
        .await
        .expect_err("a simulated report where a real device is expected");
    assert!(refusal.contains("simulated"), "{refusal}");
    conformance::link(&rig.monitor, &expect(true), rig.device.as_ref())
        .await
        .expect("a simulated report, expected as one");
}

fn ag_manifest() -> serde_json::Value {
    let path = std::path::Path::new(env!("CARGO_MANIFEST_DIR"))
        .join("../d1fw-ee-manifest/tests/fixtures/d1-ee-dh-ag100100.manifest.json");
    serde_json::from_str(&std::fs::read_to_string(path).unwrap()).unwrap()
}

#[test]
fn the_identity_is_the_manifest_id_version_and_a_listed_non_flange_link() {
    let manifest = ProviderManifest::from_value(&ag_manifest()).unwrap();
    let identity =
        LinkIdentity::from_manifest(&manifest, "ag/ag-100-100", Transport::UsbSerial).unwrap();
    assert_eq!(
        identity,
        LinkIdentity {
            provider: "d1-firmware.end-effector.dh.ag100100".to_owned(),
            version: "0.2.0".to_owned(),
            driver: "ag-100-100".to_owned(),
            model: "ag/ag-100-100".to_owned(),
            transport: Transport::UsbSerial,
        }
    );
    let unlisted = LinkIdentity::from_manifest(&manifest, "ag/ag-100-100", Transport::Ethernet)
        .expect_err("ethernet is not among the model's links");
    assert!(unlisted.contains("ethernet"), "{unlisted}");
    let unknown = LinkIdentity::from_manifest(&manifest, "ag/other", Transport::Can)
        .expect_err("no such model");
    assert!(unknown.contains("ag/other"), "{unknown}");
}

/// The link vocabulary of the report is the manifest's `models[].links`
/// vocabulary without `flange`.
#[test]
fn the_transport_vocabulary_is_the_manifest_links_without_flange() {
    let schema = d1fw_ee_manifest::schema();
    let mut manifest: Vec<String> = schema
        .pointer("/$defs/model/properties/links/items/enum")
        .and_then(serde_json::Value::as_array)
        .expect("the links vocabulary")
        .iter()
        .map(|token| token.as_str().unwrap().to_owned())
        .filter(|token| token != "flange")
        .collect();
    let mut transports: Vec<String> = Transport::ALL
        .iter()
        .map(|transport| transport.as_str().to_owned())
        .collect();
    manifest.sort();
    transports.sort();
    assert_eq!(transports, manifest);
    assert!("flange".parse::<Transport>().is_err());
}
