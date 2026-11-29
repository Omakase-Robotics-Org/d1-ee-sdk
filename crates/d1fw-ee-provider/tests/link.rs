//! The direct-link report channel (`end_effector_link.shm/1`) as the
//! runtime publishes it, seen from a raw subscriber: the fixed 20 ms
//! period whatever the state period (L-P1), the declaration epoch at a
//! redeclare (L-R1), nothing published for a provider without reports, the
//! service present from the start without one, and the fields the runtime
//! stamps.

use std::{
    sync::{
        Arc, Mutex, OnceLock, Weak,
        atomic::{AtomicBool, AtomicU64, Ordering},
    },
    time::{Duration, Instant},
};

use async_trait::async_trait;
use d1fw_ee_provider::{
    Descriptor, LinkReport, Provider, ProviderError, ProviderHandle, ServeOptions, ServiceNames,
    SetCommand, ShmRoot, State, TestProvider, Transport,
    contract::{self, clock, names as suffix},
    link_contract::{self, model::Sample},
    serve,
};

fn names() -> ServiceNames {
    ServiceNames::new("vendor/ee/link").unwrap()
}

fn descriptor() -> Descriptor {
    Descriptor {
        node_id: None,
        ..TestProvider::gripper_descriptor()
    }
}

fn report(readings: u64, last_reading_mono_ns: u64) -> LinkReport {
    LinkReport {
        transport: Transport::Ethernet,
        protocol: "udp".to_owned(),
        provider: "vendor.test-hand".to_owned(),
        version: "0.4.0".to_owned(),
        driver: "test-gripper".to_owned(),
        model: "test/one-joint".to_owned(),
        readings,
        last_reading_mono_ns,
        simulated: false,
    }
}

/// A device whose frames a test advances: `readings` counts them and
/// `last_ns` is when the newest one was received.
#[derive(Default)]
struct Device {
    readings: AtomicU64,
    last_ns: AtomicU64,
}

impl Device {
    fn frame(&self) {
        self.last_ns.store(clock::monotonic_ns(), Ordering::SeqCst);
        self.readings.fetch_add(1, Ordering::SeqCst);
    }
}

/// A provider reporting `device`'s counter; while `provider_id` is empty
/// its reports do not encode.
struct Linked {
    device: Arc<Device>,
    reporting: AtomicBool,
    provider_id: Mutex<String>,
    driver: Mutex<String>,
    model: Mutex<String>,
}

impl Linked {
    fn new(device: Arc<Device>) -> Self {
        Self {
            device,
            reporting: AtomicBool::new(true),
            provider_id: Mutex::new("vendor.test-hand".to_owned()),
            driver: Mutex::new("test-gripper".to_owned()),
            model: Mutex::new("test/one-joint".to_owned()),
        }
    }
}

#[async_trait]
impl Provider for Linked {
    fn descriptor(&self) -> Descriptor {
        descriptor()
    }
    async fn set(&self, _command: SetCommand) -> Result<(), ProviderError> {
        Ok(())
    }
    async fn joints(&self, _targets: Vec<f64>, _timestamp_us: u64) -> Result<(), ProviderError> {
        Ok(())
    }
    async fn read(&self) -> Result<State, ProviderError> {
        Ok(State {
            openness: Some(1.0),
            joints: vec![1.0],
            velocity: vec![Some(0.0)],
            live: true,
            ..State::default()
        })
    }
    async fn stop(&self) -> Result<(), ProviderError> {
        Ok(())
    }
    fn link_report(&self) -> Option<LinkReport> {
        if !self.reporting.load(Ordering::SeqCst) {
            return None;
        }
        let mut report = report(
            self.device.readings.load(Ordering::SeqCst),
            self.device.last_ns.load(Ordering::SeqCst),
        );
        report.provider = self.provider_id.lock().unwrap().clone();
        report.driver = self.driver.lock().unwrap().clone();
        report.model = self.model.lock().unwrap().clone();
        Some(report)
    }
}

/// The daemon's side of the link topic and the descriptor topic, raw.
struct RawLink {
    link: iceoryx2::port::subscriber::Subscriber<
        link_contract::ports::Ipc,
        link_contract::wire::Report,
        (),
    >,
    descriptor: iceoryx2::port::subscriber::Subscriber<
        contract::ports::Ipc,
        contract::wire::Descriptor,
        (),
    >,
    state: iceoryx2::port::subscriber::Subscriber<contract::ports::Ipc, contract::wire::State, ()>,
    _node: iceoryx2::prelude::Node<contract::ports::Ipc>,
}

/// One received sample: when it arrived, and what it decoded to.
#[derive(Debug, Clone)]
struct Got {
    receipt_mono_ns: u64,
    sample: Sample,
}

impl RawLink {
    fn open(root: &ShmRoot) -> Self {
        let node = root.node("raw-link").unwrap();
        let names = names();
        Self {
            link: link_contract::ports::open_topic(
                &node,
                &link_contract::names::service_name(names.base()),
            )
            .unwrap()
            .subscriber_builder()
            .create()
            .unwrap(),
            descriptor: contract::ports::open_topic::<contract::wire::Descriptor>(
                &node,
                &names.name(suffix::DESCRIPTOR),
                contract::ports::DESCRIPTOR_TOPIC,
            )
            .unwrap()
            .subscriber_builder()
            .create()
            .unwrap(),
            state: contract::ports::open_topic::<contract::wire::State>(
                &node,
                &names.name(suffix::STATE),
                contract::ports::STATE_TOPIC,
            )
            .unwrap()
            .subscriber_builder()
            .create()
            .unwrap(),
            _node: node,
        }
    }

    /// The provider instance and generation of the newest descriptor.
    async fn target(&self) -> (u64, u64) {
        let deadline = Instant::now() + Duration::from_secs(5);
        loop {
            if let Ok(Some(sample)) = self.descriptor.receive() {
                let (_, generation) =
                    contract::model::Descriptor::from_wire(sample.payload()).unwrap();
                return (sample.payload().header.instance_id, generation);
            }
            assert!(Instant::now() < deadline, "no descriptor");
            tokio::time::sleep(Duration::from_millis(2)).await;
        }
    }

    /// Every link sample received for `wait`, each decoded (a sample that
    /// does not decode fails the test).
    async fn collect(&self, wait: Duration) -> Vec<Got> {
        let deadline = Instant::now() + wait;
        let mut got = Vec::new();
        while Instant::now() < deadline {
            while let Ok(Some(sample)) = self.link.receive() {
                let receipt_mono_ns = clock::monotonic_ns();
                let decoded = Sample::from_wire(sample.payload())
                    .unwrap_or_else(|violation| panic!("a sample does not decode: {violation}"));
                got.push(Got {
                    receipt_mono_ns,
                    sample: decoded,
                });
            }
            tokio::time::sleep(Duration::from_millis(1)).await;
        }
        got
    }

    fn states(&self) -> usize {
        let mut count = 0;
        while let Ok(Some(_)) = self.state.receive() {
            count += 1;
        }
        count
    }
}

fn options(root: &ShmRoot, state_period: Duration) -> ServeOptions {
    let mut options = ServeOptions::new(root.clone(), names());
    options.state_period = state_period;
    options
}

/// A task that delivers a device frame every `period` until dropped.
fn stream(device: &Arc<Device>, period: Duration) -> tokio::task::JoinHandle<()> {
    let device = Arc::clone(device);
    tokio::spawn(async move {
        let mut interval = tokio::time::interval(period);
        loop {
            interval.tick().await;
            device.frame();
        }
    })
}

/// L-P1: with `state_period = 1 s` the runtime still publishes a link
/// report every 20 ms, and while the device advances each one is a proof.
#[tokio::test(flavor = "multi_thread")]
async fn l_p1_link_reports_every_20_ms_whatever_the_state_period() {
    let root = ShmRoot::scratch();
    let device = Arc::new(Device::default());
    let streaming = stream(&device, Duration::from_millis(5));
    let provider = Arc::new(Linked::new(Arc::clone(&device)));
    let _handle = serve(provider, options(&root, Duration::from_secs(1)))
        .await
        .unwrap();
    let raw = RawLink::open(&root);
    raw.target().await;
    // Settle past the start, then take a fresh second.
    raw.collect(Duration::from_millis(100)).await;
    raw.states();
    let got = raw.collect(Duration::from_secs(1)).await;
    let states = raw.states();
    streaming.abort();

    assert!(
        states <= 2,
        "the state period is 1 s, yet {states} states came in one second"
    );
    assert!(
        got.len() >= 40,
        "{} link reports in one second; at 20 ms there are 50",
        got.len()
    );
    let mut gaps: Vec<u64> = got
        .windows(2)
        .map(|pair| (pair[1].sample.mono_ns - pair[0].sample.mono_ns) / 1_000_000)
        .collect();
    gaps.sort_unstable();
    let median = gaps[gaps.len() / 2];
    assert!(
        (15..=25).contains(&median),
        "median gap {median} ms, the period is {} ms: {gaps:?}",
        link_contract::LINK_PERIOD_MS
    );
    assert!(
        gaps.last().copied().unwrap_or(0) < link_contract::PROOF_SPACING_MS,
        "a gap of {:?} ms between two link reports",
        gaps.last()
    );
    let mut proofs = 0;
    for pair in got.windows(2) {
        assert!(
            link_contract::model::is_proof(
                &pair[1].sample,
                Some(&pair[0].sample),
                pair[1].receipt_mono_ns,
                false
            ),
            "not a proof while the device advances: {:?} after {:?}",
            pair[1],
            pair[0]
        );
        proofs += 1;
    }
    assert!(proofs >= link_contract::ACQUIRE_PROOFS as usize);
}

/// A provider whose report is the number of its snapshot (`readings`), and
/// which redeclares from inside the snapshot numbered `trigger`: that
/// snapshot is taken before the redeclare and handed to the runtime after
/// it, 5 ms later, when the port thread has had time to take the
/// redeclaration first.
struct Snapshots {
    handle: OnceLock<Weak<ProviderHandle>>,
    taken: AtomicU64,
    triggers: Vec<u64>,
}

#[async_trait]
impl Provider for Snapshots {
    fn descriptor(&self) -> Descriptor {
        descriptor()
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
        let n = self.taken.fetch_add(1, Ordering::SeqCst) + 1;
        let snapshot = report(n, clock::monotonic_ns());
        if let Some(position) = self.triggers.iter().position(|&trigger| trigger == n)
            && let Some(handle) = self.handle.get().and_then(Weak::upgrade)
        {
            let node = u16::try_from(position + 1).unwrap();
            handle
                .redeclare(Descriptor {
                    node_id: Some(node),
                    ..descriptor()
                })
                .unwrap();
            std::thread::sleep(Duration::from_millis(5));
        }
        Some(snapshot)
    }
}

/// L-R1: a report produced before `redeclare()` (and handed over after it)
/// is never published with the new generation, and every report published
/// with a generation was produced after the redeclare that made it.
#[tokio::test(flavor = "multi_thread")]
async fn l_r1_a_report_taken_before_a_redeclare_never_carries_the_new_generation() {
    let root = ShmRoot::scratch();
    let triggers = vec![10, 20, 30];
    let provider = Arc::new(Snapshots {
        handle: OnceLock::new(),
        taken: AtomicU64::new(0),
        triggers: triggers.clone(),
    });
    let handle = Arc::new(
        serve(
            Arc::clone(&provider) as Arc<dyn Provider>,
            options(&root, Duration::from_millis(20)),
        )
        .await
        .unwrap(),
    );
    provider.handle.set(Arc::downgrade(&handle)).unwrap();
    let raw = RawLink::open(&root);
    raw.target().await;
    let got = raw.collect(Duration::from_millis(900)).await;
    assert!(
        provider.taken.load(Ordering::SeqCst) > 35,
        "the provider was asked for {} reports",
        provider.taken.load(Ordering::SeqCst)
    );

    // Generation g is in force from the (g-1)-th redeclare, made inside
    // snapshot triggers[g-2], to the g-th, made inside triggers[g-1]. A
    // snapshot labelled g was taken strictly between them: one taken before
    // the redeclare that started g (the straddling one included) never
    // carries g, and none carries g once the next redeclare began.
    for got in &got {
        let generation = usize::try_from(got.sample.descriptor_generation).unwrap();
        let snapshot = got.sample.report.readings;
        let after = if generation >= 2 {
            triggers[generation - 2]
        } else {
            0
        };
        let before = triggers.get(generation - 1).copied().unwrap_or(u64::MAX);
        assert!(
            after < snapshot && snapshot < before,
            "snapshot {snapshot} published with generation {generation}; that generation may \
             carry only snapshots taken after snapshot {after} and before snapshot {before}"
        );
    }
    for generation in 1..=4 {
        assert!(
            got.iter()
                .any(|got| got.sample.descriptor_generation == generation),
            "no report published with generation {generation}: {:?}",
            got.iter()
                .map(|got| (got.sample.report.readings, got.sample.descriptor_generation))
                .collect::<Vec<_>>()
        );
    }
    drop(handle);
}

/// A provider that never returns a report gets nothing published; one
/// whose report does not encode gets nothing published until it does.
#[tokio::test(flavor = "multi_thread")]
async fn no_report_and_an_invalid_report_publish_nothing() {
    let root = ShmRoot::scratch();
    let device = Arc::new(Device::default());
    let streaming = stream(&device, Duration::from_millis(5));
    let provider = Arc::new(Linked::new(Arc::clone(&device)));
    provider.reporting.store(false, Ordering::SeqCst);
    let _handle = serve(
        Arc::clone(&provider) as Arc<dyn Provider>,
        options(&root, Duration::from_millis(20)),
    )
    .await
    .unwrap();
    let raw = RawLink::open(&root);
    raw.target().await;
    assert!(
        raw.collect(Duration::from_millis(200)).await.is_empty(),
        "published while link_report() is None"
    );

    provider.provider_id.lock().unwrap().clear();
    provider.reporting.store(true, Ordering::SeqCst);
    assert!(
        raw.collect(Duration::from_millis(200)).await.is_empty(),
        "a report with an empty provider id was published"
    );

    *provider.provider_id.lock().unwrap() = "vendor.test-hand".to_owned();
    let got = raw.collect(Duration::from_millis(200)).await;
    streaming.abort();
    assert!(
        got.len() >= 5,
        "{} reports once the report encodes",
        got.len()
    );
}

/// Open the link topic only if it exists: unlike `ports::open_topic`, this
/// never creates the service, so it shows who did.
fn open_existing_link(
    node: &iceoryx2::prelude::Node<link_contract::ports::Ipc>,
) -> Option<
    iceoryx2::service::port_factory::publish_subscribe::PortFactory<
        link_contract::ports::Ipc,
        link_contract::wire::Report,
        (),
    >,
> {
    let name =
        iceoryx2::prelude::ServiceName::new(&link_contract::names::service_name(names().base()))
            .unwrap();
    node.service_builder(&name)
        .publish_subscribe::<link_contract::wire::Report>()
        .open()
        .ok()
}

/// `<base>/link` exists from the provider's start, created by the runtime
/// even when `link_report()` is `None` (rule 5): no subscriber has created it,
/// and nothing is published on it.
#[tokio::test(flavor = "multi_thread")]
async fn the_link_service_exists_from_the_start_without_a_report() {
    let root = ShmRoot::scratch();
    let node = root.node("open-only").unwrap();
    assert!(
        open_existing_link(&node).is_none(),
        "the link service exists before any provider"
    );
    let provider = Arc::new(Linked::new(Arc::new(Device::default())));
    provider.reporting.store(false, Ordering::SeqCst);
    let _handle = serve(
        Arc::clone(&provider) as Arc<dyn Provider>,
        options(&root, Duration::from_millis(20)),
    )
    .await
    .unwrap();
    let link = open_existing_link(&node).expect("the provider created <base>/link");
    let subscriber = link.subscriber_builder().create().unwrap();
    tokio::time::sleep(Duration::from_millis(200)).await;
    assert!(
        subscriber.receive().unwrap().is_none(),
        "published while link_report() is None"
    );
}

/// A driver or a model of 65 bytes, one past the descriptor's limit, is
/// refused at the provider side (nothing published); 64 bytes each are
/// published whole.
#[tokio::test(flavor = "multi_thread")]
async fn a_65_byte_driver_or_model_is_refused_at_the_provider() {
    let root = ShmRoot::scratch();
    let device = Arc::new(Device::default());
    let streaming = stream(&device, Duration::from_millis(5));
    let provider = Arc::new(Linked::new(Arc::clone(&device)));
    let at_limit = "x".repeat(contract::NAME_LEN);
    let over = "x".repeat(contract::NAME_LEN + 1);
    *provider.driver.lock().unwrap() = over.clone();
    let _handle = serve(
        Arc::clone(&provider) as Arc<dyn Provider>,
        options(&root, Duration::from_millis(20)),
    )
    .await
    .unwrap();
    let raw = RawLink::open(&root);
    raw.target().await;
    assert!(
        raw.collect(Duration::from_millis(200)).await.is_empty(),
        "a report with a 65-byte driver was published"
    );

    *provider.driver.lock().unwrap() = at_limit.clone();
    *provider.model.lock().unwrap() = over;
    assert!(
        raw.collect(Duration::from_millis(200)).await.is_empty(),
        "a report with a 65-byte model was published"
    );

    *provider.model.lock().unwrap() = at_limit.clone();
    let got = raw.collect(Duration::from_millis(200)).await;
    streaming.abort();
    assert!(got.len() >= 5, "{} reports at 64 bytes", got.len());
    for got in &got {
        assert_eq!(got.sample.report.driver, at_limit);
        assert_eq!(got.sample.report.model, at_limit);
    }
}

/// What the runtime stamps: the instance and generation of the descriptor,
/// `seq` strictly increasing, `mono_ns` at publish (not before the newest
/// reading), and each sample passes the daemon's checks in order.
#[tokio::test(flavor = "multi_thread")]
async fn the_runtime_stamps_instance_generation_seq_and_publish_time() {
    let root = ShmRoot::scratch();
    let device = Arc::new(Device::default());
    let streaming = stream(&device, Duration::from_millis(5));
    let provider = Arc::new(Linked::new(Arc::clone(&device)));
    let handle = serve(provider, options(&root, Duration::from_millis(20)))
        .await
        .unwrap();
    let raw = RawLink::open(&root);
    let (instance, generation) = raw.target().await;
    assert_eq!(instance, handle.instance_id());
    let got = raw.collect(Duration::from_millis(300)).await;
    streaming.abort();
    assert!(got.len() >= 8, "{} samples", got.len());
    let accepted = link_contract::model::Accepted {
        instance_id: instance,
        descriptor_generation: generation,
    };
    let mut previous: Option<&Sample> = None;
    for got in &got {
        let sample = &got.sample;
        assert_eq!(sample.instance_id, instance);
        assert_eq!(sample.descriptor_generation, 1);
        assert!(sample.mono_ns >= sample.report.last_reading_mono_ns);
        assert!(sample.mono_ns <= got.receipt_mono_ns);
        link_contract::model::check_received(sample, previous, accepted, got.receipt_mono_ns)
            .unwrap_or_else(|violation| panic!("{violation}: {sample:?}"));
        previous = Some(sample);
    }
    assert!(got[0].sample.seq >= 1);
}
