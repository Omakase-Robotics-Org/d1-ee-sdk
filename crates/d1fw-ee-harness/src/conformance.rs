//! The lifecycle every provider process must follow (`end_effector.shm/1`
//! §4 and §7), checked against a [`Host`]: it announces a valid declaration
//! and becomes available; every verb its declaration lists is answered
//! (`set`, `clear_fault` and `registers` on an idle device, then `joints`,
//! then `stop`); killed with SIGKILL, the side turns unavailable for
//! want of a heartbeat and a stop raised meanwhile is refused; restarted,
//! the same declaration is taken back; SIGTERM ends it with status 0.
//!
//! [`link`] is the direct-link counterpart (`end_effector_link.shm/1` §7),
//! run against a [`LinkMonitor`] on a provider served over a mock of its
//! device.

use std::{process::Command, time::Duration};

use d1fw_ee_link_contract::{self as link_contract, model::Transport, model::is_proof};
use d1fw_ee_manifest::{Link, ProviderManifest};
use d1fw_ee_shm_contract::{clock, model};

use crate::{
    host::{Host, SetRequest},
    link::{LinkMonitor, Received},
    process::ProviderProcess,
};

/// How long the lifecycle waits for a provider to become available.
pub const AVAILABLE_WAIT: Duration = Duration::from_secs(20);

/// What [`lifecycle`] observed.
#[derive(Debug, Clone, PartialEq)]
pub struct Lifecycle {
    /// The accepted declaration.
    pub descriptor: model::Descriptor,
    /// The verbs the declaration lists that were driven and answered.
    pub verbs: Vec<&'static str>,
}

/// Run the provider `command` (started again after a SIGKILL with the same
/// arguments) against `host` and check its lifecycle. The host's side must
/// have no provider yet.
///
/// # Panics
///
/// On any step that does not hold, naming it.
pub async fn lifecycle(host: &Host, command: impl Fn() -> Command) -> Lifecycle {
    let root = host_root(host);
    let mut process = ProviderProcess::start(command(), &root);
    host.until_available(AVAILABLE_WAIT).await;
    let descriptor = host.descriptor().expect("an accepted declaration");
    descriptor
        .validate()
        .expect("the accepted declaration is valid");

    let mut verbs = Vec::new();
    let capabilities = descriptor.capabilities.clone();
    if capabilities.openness {
        host.set(&SetRequest::openness(0.0))
            .await
            .expect("a set to openness 0 is answered");
        host.set(&SetRequest::openness(1.0))
            .await
            .expect("a set to openness 1 is answered");
        verbs.push("set");
    }
    if capabilities.clear_fault {
        host.clear_fault().await.expect("clear_fault is answered");
        verbs.push("clear_fault");
    }
    if capabilities.registers {
        host.registers(None).await.expect("registers are answered");
        verbs.push("registers");
    }
    if capabilities.joints {
        let targets = descriptor
            .joints
            .iter()
            .map(|joint| f64::midpoint(joint.min, joint.max))
            .collect();
        host.joints(targets, clock::wall_clock_us())
            .await
            .expect("joint targets are taken");
        verbs.push("joints");
    }
    host.stop().await.expect("a stop is answered");
    verbs.push("stop");
    let deadline = std::time::Instant::now() + Duration::from_secs(5);
    let state = loop {
        if let Ok(state) = host.read().await {
            break state;
        }
        assert!(
            std::time::Instant::now() < deadline,
            "no state published: {:?}",
            host.unavailable_reason()
        );
        tokio::time::sleep(Duration::from_millis(10)).await;
    };
    assert!(
        state.joints.is_empty() || state.joints.len() == descriptor.joints.len(),
        "a state carries every declared joint or none: {state:?}"
    );

    process.kill();
    host.until(
        "the side to become unavailable",
        Duration::from_secs(10),
        |host| !host.available(),
    )
    .await;
    let reason = host.unavailable_reason().unwrap_or_default();
    assert!(reason.contains("heartbeat"), "{reason}");
    assert!(host.stop().await.is_err(), "a stop with no provider");

    let process = ProviderProcess::start(command(), &root);
    host.until_available(AVAILABLE_WAIT).await;
    assert!(
        host.descriptor()
            .is_some_and(|accepted| accepted.same_but_node(&descriptor)),
        "the restarted provider's declaration is taken back"
    );
    let status = process.terminate();
    assert!(
        status.success(),
        "SIGTERM ends the provider cleanly: {status}"
    );
    Lifecycle { descriptor, verbs }
}

fn host_root(host: &Host) -> d1fw_ee_shm_contract::root::ShmRoot {
    host.settings().root.clone()
}

/// What a direct-link provider's reports must name: the manifest's `id` and
/// `version`, the model's `driver` and `model`, and the bus it opens.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct LinkIdentity {
    /// The manifest's `id`.
    pub provider: String,
    /// The manifest's `version`.
    pub version: String,
    /// The model's `driver`.
    pub driver: String,
    /// The model's `model`.
    pub model: String,
    /// The bus, one of the model's `links` other than `flange`.
    pub transport: Transport,
}

/// The token of a manifest link, as the report's `transport` spells it.
const fn link_token(link: Link) -> &'static str {
    match link {
        Link::Flange => "flange",
        Link::Can => "can",
        Link::Canfd => "canfd",
        Link::UsbSerial => "usb-serial",
        Link::Ethernet => "ethernet",
    }
}

impl LinkIdentity {
    /// The identity of `model` of `manifest` on `transport`.
    ///
    /// # Errors
    ///
    /// When the manifest lists no such model, or the model's `links` do not
    /// list `transport`.
    pub fn from_manifest(
        manifest: &ProviderManifest,
        model: &str,
        transport: Transport,
    ) -> Result<Self, String> {
        let entry = manifest
            .model(model)
            .ok_or_else(|| format!("the manifest {} lists no model {model:?}", manifest.id))?;
        if !entry
            .links
            .iter()
            .any(|&link| link_token(link) == transport.as_str())
        {
            return Err(format!(
                "model {model:?} does not list the link {transport}: its links are {}",
                entry
                    .links
                    .iter()
                    .map(|&link| link_token(link))
                    .collect::<Vec<_>>()
                    .join(", ")
            ));
        }
        Ok(Self {
            provider: manifest.id.clone(),
            version: manifest.version.clone(),
            driver: entry.driver.clone(),
            model: entry.model.clone(),
            transport,
        })
    }
}

/// What [`link`] expects of a provider.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct LinkExpectation {
    /// The identity every report names.
    pub identity: LinkIdentity,
    /// Whether the provider runs a simulated source (its reports set
    /// `LINK_SIMULATED`); its reports are then judged as on a simulated
    /// backend.
    pub simulated: bool,
}

/// The device a provider's test serves it over, driven by [`link`].
pub trait LinkDevice {
    /// Send frames, each newer than the previous by the device's sequence.
    fn stream(&self);
    /// Send nothing.
    fn freeze(&self);
    /// Send the newest frame again and again, its sequence unchanged.
    fn repeat(&self);
}

/// What [`link`] observed.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct LinkRun {
    /// Reports accepted during the run.
    pub samples: usize,
    /// How many of them were proofs.
    pub proofs: usize,
}

/// How long [`link`] waits for the first report, and for an acquisition.
pub const LINK_WAIT: Duration = Duration::from_secs(5);

/// How long [`link`] watches the stream for the period check.
const RATE_WINDOW: Duration = Duration::from_millis(500);

fn since(monitor: &LinkMonitor, start: usize) -> Vec<Received> {
    monitor
        .received()
        .split_off(start.min(monitor.received().len()))
}

/// The proofs among `samples`, in order, and whether an acquisition
/// happened: [`link_contract::ACQUIRE_PROOFS`] successive proofs, each at
/// most [`link_contract::PROOF_SPACING_MS`] after the previous (reports
/// between them that are not proofs do not break the run: a device slower
/// than the report period advances the counter only every few reports).
fn proofs(samples: &[Received], simulated_backend: bool) -> (usize, bool) {
    let spacing = link_contract::PROOF_SPACING_MS * 1_000_000;
    let mut last: Option<&Received> = None;
    let mut count = 0;
    let mut run = 0;
    let mut acquired = false;
    for received in samples {
        if is_proof(
            &received.sample,
            last.map(|proof| &proof.sample),
            received.receipt_mono_ns,
            simulated_backend,
        ) {
            run = match last {
                Some(proof) if received.receipt_mono_ns - proof.receipt_mono_ns <= spacing => {
                    run + 1
                }
                _ => 1,
            };
            acquired |= run >= link_contract::ACQUIRE_PROOFS;
            count += 1;
            last = Some(received);
        }
    }
    (count, acquired)
}

fn check_identity(received: &Received, expected: &LinkExpectation) -> Result<(), String> {
    let report = &received.sample.report;
    let identity = &expected.identity;
    for (field, got, want) in [
        (
            "provider",
            report.provider.as_str(),
            identity.provider.as_str(),
        ),
        (
            "version",
            report.version.as_str(),
            identity.version.as_str(),
        ),
        ("driver", report.driver.as_str(), identity.driver.as_str()),
        ("model", report.model.as_str(), identity.model.as_str()),
        (
            "transport",
            report.transport.as_str(),
            identity.transport.as_str(),
        ),
    ] {
        if got != want {
            return Err(format!(
                "the report's {field} {got:?} is not the manifest's {want:?}"
            ));
        }
    }
    if report.simulated != expected.simulated {
        return Err(format!(
            "the report is simulated={} where simulated={} is expected",
            report.simulated, expected.simulated
        ));
    }
    Ok(())
}

fn check_descriptor(monitor: &LinkMonitor, expected: &LinkExpectation) -> Result<(), String> {
    let descriptor = monitor
        .descriptor()
        .ok_or_else(|| "no descriptor".to_owned())?;
    if descriptor.driver != expected.identity.driver || descriptor.model != expected.identity.model
    {
        return Err(format!(
            "the descriptor declares driver {:?} and model {:?}, the reports name {:?} and {:?}",
            descriptor.driver, descriptor.model, expected.identity.driver, expected.identity.model
        ));
    }
    if let Some(node) = descriptor.node_id {
        return Err(format!(
            "the descriptor declares node_id {node}; a direct-link end effector declares none"
        ));
    }
    Ok(())
}

/// Wait until the reports since `start` satisfy `done`, or `wait` passes.
async fn until(
    monitor: &LinkMonitor,
    start: usize,
    wait: Duration,
    done: impl Fn(&[Received]) -> bool,
) -> bool {
    let deadline = std::time::Instant::now() + wait;
    loop {
        if done(&since(monitor, start)) {
            return true;
        }
        if std::time::Instant::now() >= deadline {
            return false;
        }
        tokio::time::sleep(Duration::from_millis(5)).await;
    }
}

/// The longest silence [`link`] accepts between two reports, and at either
/// end of a judged window: half the proof spacing, as for the period check.
const MAX_REPORT_GAP_MS: u64 = link_contract::PROOF_SPACING_MS / 2;

/// How many reports a window of `window_ns` must hold: half of one per
/// report period, as for the period check.
fn min_reports(window_ns: u64) -> u64 {
    window_ns / (link_contract::LINK_PERIOD_MS * 1_000_000) / 2
}

/// The counter must not advance in reports published more than one report
/// period after `from_mono_ns`, while the device does what `doing` names.
/// The provider must keep publishing meanwhile: the window must hold at
/// least [`min_reports`] reports with no silence over [`MAX_REPORT_GAP_MS`],
/// its ends included, or an absent report would pass the check unjudged.
async fn check_counter_holds(
    monitor: &LinkMonitor,
    doing: &str,
    from_mono_ns: u64,
) -> Result<(), String> {
    tokio::time::sleep(Duration::from_millis(link_contract::GRACE_MS + 100)).await;
    let end = clock::monotonic_ns();
    let cutoff = from_mono_ns + link_contract::LINK_PERIOD_MS * 1_000_000;
    let window: Vec<(u64, u64)> = monitor
        .received()
        .iter()
        .filter(|received| received.sample.mono_ns > cutoff && received.sample.mono_ns <= end)
        .map(|received| (received.sample.mono_ns, received.sample.report.readings))
        .collect();
    let stamps = std::iter::once(cutoff)
        .chain(window.iter().map(|&(mono_ns, _)| mono_ns))
        .chain(std::iter::once(end))
        .collect::<Vec<_>>();
    let largest_gap = stamps
        .windows(2)
        .map(|pair| (pair[1] - pair[0]) / 1_000_000)
        .max()
        .unwrap_or(u64::MAX);
    let wanted = min_reports(end - cutoff);
    if (window.len() as u64) < wanted || largest_gap > MAX_REPORT_GAP_MS {
        return Err(format!(
            "{} link reports while the device {doing} ({} ms judged, at least {wanted} wanted), \
             the largest gap {largest_gap} ms (at most {MAX_REPORT_GAP_MS} ms): the provider \
             must keep publishing every {} ms whatever the device does",
            window.len(),
            (end - cutoff) / 1_000_000,
            link_contract::LINK_PERIOD_MS
        ));
    }
    let first = window[0].1;
    match window.iter().find(|&&(_, readings)| readings != first) {
        Some(_) => Err(format!(
            "readings advanced from {first} to {} while the device {doing}: the counter must \
             count only frames received from the device, each newer than the last",
            window[window.len() - 1].1
        )),
        None => Ok(()),
    }
}

/// Run the direct-link checks (`spec/end_effector_link.shm/1.md` §7) on the
/// provider `monitor` watches, driving its mock `device`: every report
/// decodes in order and names `expected`'s identity; the descriptor
/// declares the same driver and model and no node id; while the device
/// streams, reports come every period and proofs acquire the side; a frozen
/// device and a device repeating its newest frame stop the counter within
/// one period, while reports keep coming every period; once the device
/// streams again, proofs resume. Only reports
/// accepted after the call began are judged.
///
/// # Errors
///
/// The first check that does not hold, named.
pub async fn link(
    monitor: &LinkMonitor,
    expected: &LinkExpectation,
    device: &dyn LinkDevice,
) -> Result<LinkRun, String> {
    let start = monitor.received().len();
    let rejected_before = monitor.rejected().len();
    let simulated = expected.simulated;
    device.stream();
    if !until(monitor, start, LINK_WAIT, |samples| !samples.is_empty()).await {
        return Err(format!("no link report within {LINK_WAIT:?}"));
    }
    check_descriptor(monitor, expected)?;
    for received in since(monitor, start) {
        check_identity(&received, expected)?;
    }
    if !until(monitor, start, LINK_WAIT, |samples| {
        proofs(samples, simulated).1
    })
    .await
    {
        return Err(format!(
            "no {} successive proofs within {LINK_WAIT:?} while the device streams",
            link_contract::ACQUIRE_PROOFS
        ));
    }

    let window_start = clock::monotonic_ns();
    tokio::time::sleep(RATE_WINDOW).await;
    let window: Vec<u64> = monitor
        .received()
        .iter()
        .filter(|received| received.sample.mono_ns > window_start)
        .map(|received| received.sample.mono_ns)
        .collect();
    let expected_reports = RATE_WINDOW.as_millis() / u128::from(link_contract::LINK_PERIOD_MS);
    let largest_gap = window
        .windows(2)
        .map(|pair| (pair[1] - pair[0]) / 1_000_000)
        .max()
        .unwrap_or(u64::MAX);
    if (window.len() as u128) < expected_reports / 2 || largest_gap > MAX_REPORT_GAP_MS {
        return Err(format!(
            "{} reports in {RATE_WINDOW:?} (a report every {} ms makes {expected_reports}), the \
             largest gap {largest_gap} ms",
            window.len(),
            link_contract::LINK_PERIOD_MS
        ));
    }

    device.freeze();
    check_counter_holds(monitor, "was frozen", clock::monotonic_ns()).await?;
    device.repeat();
    check_counter_holds(monitor, "repeated its newest frame", clock::monotonic_ns()).await?;

    let resumed = monitor.received().len();
    device.stream();
    if !until(monitor, resumed, LINK_WAIT, |samples| {
        proofs(samples, simulated).1
    })
    .await
    {
        return Err(format!(
            "proofs did not resume within {LINK_WAIT:?} once the device streamed again"
        ));
    }

    let judged = since(monitor, start);
    for received in &judged {
        check_identity(received, expected)?;
    }
    check_descriptor(monitor, expected)?;
    let rejected = monitor.rejected();
    if rejected.len() > rejected_before {
        return Err(format!(
            "reports refused: {:?}",
            &rejected[rejected_before..]
        ));
    }
    Ok(LinkRun {
        samples: judged.len(),
        proofs: proofs(&judged, simulated).0,
    })
}
