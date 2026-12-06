//! The lifecycle every provider process must follow (`end_effector.shm/1`
//! §4 and §7), checked against a [`Host`]: it announces a valid declaration
//! and becomes available; every verb its declaration lists is answered
//! (`set`, `clear_fault` and `registers` on an idle device, then `joints`,
//! then `stop`); killed with SIGKILL, the side turns unavailable for
//! want of a heartbeat and a stop raised meanwhile is refused; restarted,
//! the same declaration is taken back; SIGTERM ends it with status 0.
//!
//! [`lane`] checks the direct command lane (`end_effector_lane.shm/1` §5)
//! of a provider that offers one: every verdict, the latch, the stop, the
//! command ceiling, the keep-alive and the exclusivity with `set`.
//!
//! [`calibration`] checks the calibration procedures
//! (`end_effector_calibration.shm/1` §5) of a provider that declares some:
//! the report, a start, the refusals of a second start, an unknown
//! procedure and a stale target, the exclusivity with `set`, an abort and
//! the stop.

use std::{process::Command, time::Duration};

use d1fw_ee_shm_contract::{clock, model};

use d1fw_ee_lane::{
    Mode,
    gate::Verdict,
    model::EchoRecord,
    sender::{LaneSender, Ticket},
};

use d1fw_ee_calibration::{
    RunState, Status,
    model::{RequestKind, Run},
};

use crate::{
    calibration::{CalibrationDaemon, is},
    host::{Host, SetRequest},
    lane::LaneDaemon,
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

/// What [`lane`] observed: every verdict it asked for, in order.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct LaneConformance {
    /// The verdicts checked.
    pub verdicts: Vec<d1fw_ee_lane::gate::Verdict>,
    /// Whether the command ceiling was exercised (the declaration names one).
    pub ceiling: bool,
}

/// How long [`lane`] waits for one verdict.
const VERDICT_WAIT: Duration = Duration::from_secs(3);

async fn expect_verdict(
    daemon: &LaneDaemon,
    sender: &LaneSender,
    command: &d1fw_ee_lane::frame::Command,
    expected: Verdict,
    what: &str,
    seen: &mut Vec<Verdict>,
) -> EchoRecord {
    sender
        .send_raw(&command.encode())
        .unwrap_or_else(|error| panic!("{what}: the lane endpoint refused the datagram: {error}"));
    let echo = daemon
        .verdict(command.sender_instance_id, command.seq, VERDICT_WAIT)
        .await
        .unwrap_or_else(|| panic!("{what}: no echo within {VERDICT_WAIT:?}"));
    assert_eq!(
        echo.verdict,
        expected,
        "{what}: verdict {} where {} was due",
        echo.verdict.as_str(),
        expected.as_str()
    );
    seen.push(expected);
    echo
}

/// Drive a provider that serves `host`'s side and offers a lane through
/// every rule of `end_effector_lane.shm/1` §5, with `daemon` publishing the
/// side's lane control. The side must be available, its declaration must
/// list `joints`, and nobody may hold the lane.
///
/// # Panics
///
/// On any rule that does not hold, naming it.
#[allow(clippy::too_many_lines)]
pub async fn lane(daemon: &LaneDaemon, host: &Host) -> LaneConformance {
    let descriptor = host.descriptor().expect("an accepted declaration");
    assert!(descriptor.capabilities.joints, "a lane needs `joints`");
    let offer = daemon.until_offered(Duration::from_secs(5)).await;
    assert!(
        offer.modes.contains(&Mode::Joints),
        "the offer names joints"
    );
    let mid: Vec<f64> = descriptor
        .joints
        .iter()
        .map(|joint| f64::midpoint(joint.min, joint.max))
        .collect();
    let mut sender = LaneSender::new(&offer.endpoint).expect("a lane sender");
    let mut seen = Vec::new();
    let unused = Ticket {
        generation: daemon.authority().generation,
        lane_token: 1,
        keepalive_ms: 200,
    };

    // The offer can precede the provider's first control sample: until that
    // sample arrives every command is control_absent, which is not a defect.
    let deadline = std::time::Instant::now() + VERDICT_WAIT;
    loop {
        let command = sender.stamp(&unused, &mid);
        sender
            .send_raw(&command.encode())
            .expect("the lane endpoint takes a datagram");
        let echo = daemon
            .verdict(command.sender_instance_id, command.seq, VERDICT_WAIT)
            .await
            .expect("before a grant: an echo");
        if echo.verdict == Verdict::ControlAbsent && std::time::Instant::now() < deadline {
            tokio::time::sleep(Duration::from_millis(10)).await;
            continue;
        }
        assert_eq!(
            echo.verdict,
            Verdict::NotGranted,
            "before a grant: verdict {} where not_granted was due",
            echo.verdict.as_str()
        );
        seen.push(Verdict::NotGranted);
        break;
    }

    let grant = daemon.grant("conformance");
    assert_eq!(grant.endpoint, offer.endpoint);
    let ticket = grant.ticket;
    // The provider takes the grant on the control sample published with it.
    tokio::time::sleep(Duration::from_millis(50)).await;
    let command = sender.stamp(&ticket, &mid);
    let echo = expect_verdict(
        daemon,
        &sender,
        &command,
        Verdict::Accepted,
        "a granted command",
        &mut seen,
    )
    .await;
    assert_eq!(echo.targets, mid, "the echo carries the delivered targets");
    assert_eq!(echo.generation, ticket.generation);

    if descriptor.capabilities.openness {
        let refused = host.set(&SetRequest::openness(0.5)).await;
        assert!(
            refused.is_err(),
            "a set while the lane is granted is refused (the two paths are exclusive)"
        );
    }

    let mut wrong = sender.stamp(&ticket, &mid);
    wrong.lane_token ^= 0x5a5a;
    expect_verdict(
        daemon,
        &sender,
        &wrong,
        Verdict::BadToken,
        "another token",
        &mut seen,
    )
    .await;
    let mut wrong = sender.stamp(&ticket, &mid);
    wrong.generation += 1;
    expect_verdict(
        daemon,
        &sender,
        &wrong,
        Verdict::StaleGeneration,
        "another generation",
        &mut seen,
    )
    .await;
    let short: Vec<f64> = mid.iter().skip(1).copied().collect();
    let wrong = sender.stamp(&ticket, &short);
    expect_verdict(
        daemon,
        &sender,
        &wrong,
        Verdict::Count,
        "another joint count",
        &mut seen,
    )
    .await;
    let mut beyond = mid.clone();
    beyond[0] = descriptor.joints[0].max + 1.0;
    let wrong = sender.stamp(&ticket, &beyond);
    expect_verdict(
        daemon,
        &sender,
        &wrong,
        Verdict::Limits,
        "a target past its limit",
        &mut seen,
    )
    .await;
    let mut nan = mid.clone();
    nan[0] = f64::NAN;
    let wrong = sender.stamp(&ticket, &nan);
    expect_verdict(
        daemon,
        &sender,
        &wrong,
        Verdict::Limits,
        "a target that is not finite",
        &mut seen,
    )
    .await;
    let mut wrong = sender.stamp(&ticket, &mid);
    wrong.mono_ns = wrong.mono_ns.saturating_sub(300_000_000);
    expect_verdict(
        daemon,
        &sender,
        &wrong,
        Verdict::Stale,
        "a command 300 ms old",
        &mut seen,
    )
    .await;
    let mut wrong = sender.stamp(&ticket, &mid);
    wrong.mono_ns += 50_000_000;
    expect_verdict(
        daemon,
        &sender,
        &wrong,
        Verdict::Future,
        "a command from the future",
        &mut seen,
    )
    .await;
    let mut wrong = sender.stamp(&ticket, &mid);
    wrong.timestamp_us = command.timestamp_us;
    expect_verdict(
        daemon,
        &sender,
        &wrong,
        Verdict::NotNewer,
        "a timestamp not newer",
        &mut seen,
    )
    .await;
    let mut wrong = sender.stamp(&ticket, &mid);
    wrong.keepalive_ms = offer.max_keepalive_ms + 1;
    expect_verdict(
        daemon,
        &sender,
        &wrong,
        Verdict::Keepalive,
        "a keep-alive past the offer",
        &mut seen,
    )
    .await;
    sender
        .send_raw(&[0_u8; 17])
        .expect("the endpoint takes a datagram");
    seen.push(Verdict::Malformed);

    // The latch, then a stop that spends the grant.
    daemon.set_latched(true);
    tokio::time::sleep(Duration::from_millis(50)).await;
    let command = sender.stamp(&ticket, &mid);
    expect_verdict(
        daemon,
        &sender,
        &command,
        Verdict::KillLatched,
        "under the latch",
        &mut seen,
    )
    .await;
    daemon.set_latched(false);
    tokio::time::sleep(Duration::from_millis(50)).await;
    let command = sender.stamp(&ticket, &mid);
    expect_verdict(
        daemon,
        &sender,
        &command,
        Verdict::Accepted,
        "after the latch is released",
        &mut seen,
    )
    .await;
    daemon.raise_stop();
    tokio::time::sleep(Duration::from_millis(50)).await;
    let command = sender.stamp(&ticket, &mid);
    expect_verdict(
        daemon,
        &sender,
        &command,
        Verdict::Spent,
        "after a stop",
        &mut seen,
    )
    .await;
    let ticket = daemon.grant("conformance").ticket;
    tokio::time::sleep(Duration::from_millis(50)).await;
    let command = sender.stamp(&ticket, &mid);
    expect_verdict(
        daemon,
        &sender,
        &command,
        Verdict::Accepted,
        "under a new grant",
        &mut seen,
    )
    .await;

    // The command ceiling: three at once deliver the first and the newest.
    // A slot of the ceiling, and some: the next command finds it open.
    let slot = descriptor
        .capabilities
        .max_command_hz
        .map_or(Duration::ZERO, |hz| {
            Duration::from_secs_f64(1.0 / f64::from(hz.max(1)))
        })
        + Duration::from_millis(20);
    let ceiling = descriptor
        .capabilities
        .max_command_hz
        .is_some_and(|hz| hz <= 500);
    if ceiling {
        tokio::time::sleep(slot).await;
        let first = sender.stamp(&ticket, &mid);
        let second = sender.stamp(&ticket, &mid);
        let third = sender.stamp(&ticket, &mid);
        for command in [&first, &second, &third] {
            sender.send_raw(&command.encode()).expect("send");
        }
        for (command, verdict) in [
            (&first, Verdict::Accepted),
            (&second, Verdict::Superseded),
            (&third, Verdict::Accepted),
        ] {
            let echo = daemon
                .verdict(command.sender_instance_id, command.seq, VERDICT_WAIT)
                .await
                .expect("a verdict for each of three commands sent at once");
            assert_eq!(echo.verdict, verdict, "the ceiling: newest wins");
        }
        seen.push(Verdict::Superseded);
    }

    // The keep-alive: a writer that falls silent is stopped.
    let short_keepalive = Ticket {
        keepalive_ms: 50,
        ..ticket
    };
    tokio::time::sleep(slot).await;
    let command = sender.stamp(&short_keepalive, &mid);
    expect_verdict(
        daemon,
        &sender,
        &command,
        Verdict::Accepted,
        "a short keep-alive",
        &mut seen,
    )
    .await;
    let deadline = std::time::Instant::now() + VERDICT_WAIT;
    loop {
        let lapsed = daemon
            .echoes()
            .iter()
            .any(|echo| echo.verdict == Verdict::Lapsed && echo.sender_seq == command.seq);
        if lapsed {
            break;
        }
        assert!(
            std::time::Instant::now() < deadline,
            "no lapse echoed after a 50 ms keep-alive ran out"
        );
        tokio::time::sleep(Duration::from_millis(10)).await;
    }
    seen.push(Verdict::Lapsed);

    // A release, then the daemon falling silent.
    daemon.revoke();
    tokio::time::sleep(Duration::from_millis(50)).await;
    let command = sender.stamp(&ticket, &mid);
    expect_verdict(
        daemon,
        &sender,
        &command,
        Verdict::NotGranted,
        "after a release",
        &mut seen,
    )
    .await;
    if descriptor.capabilities.openness {
        host.set(&SetRequest::openness(0.5))
            .await
            .expect("a set is taken again once the lane is released");
    }
    let ticket = daemon.grant("conformance").ticket;
    daemon.set_silent(true);
    tokio::time::sleep(Duration::from_millis(d1fw_ee_lane::CONTROL_ABSENT_MS + 150)).await;
    let command = sender.stamp(&ticket, &mid);
    expect_verdict(
        daemon,
        &sender,
        &command,
        Verdict::ControlAbsent,
        "with no control",
        &mut seen,
    )
    .await;
    daemon.set_silent(false);
    daemon.revoke();
    tokio::time::sleep(Duration::from_millis(50)).await;
    LaneConformance {
        verdicts: seen,
        ceiling,
    }
}

/// What [`calibration`] observed.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct CalibrationConformance {
    /// The ids of the procedures the provider declares.
    pub procedures: Vec<String>,
    /// Every status the provider answered, in order.
    pub statuses: Vec<Status>,
}

/// Drive a provider that serves `host`'s side and declares calibration
/// procedures through `end_effector_calibration.shm/1` §5, with `daemon`
/// reading its report. `procedure` must be one it declares and must run
/// for at least one second on the device the provider drives; no run may
/// stand when this starts. The side must be available.
///
/// # Panics
///
/// On any rule that does not hold, naming it.
pub async fn calibration(
    daemon: &CalibrationDaemon,
    host: &Host,
    procedure: &str,
) -> CalibrationConformance {
    const WAIT: Duration = Duration::from_secs(3);
    let descriptor = host.descriptor().expect("an accepted declaration");
    let report = daemon.until_reported(Duration::from_secs(5)).await;
    let procedures: Vec<String> = report.procedures.iter().map(|p| p.id.clone()).collect();
    assert!(
        procedures.iter().any(|id| id == procedure),
        "{procedure} is declared: {procedures:?}"
    );
    assert!(
        report
            .run
            .as_ref()
            .is_none_or(|run| run.state != RunState::Running),
        "no run stands at the start"
    );
    let mut statuses = Vec::new();
    let mut expect = |what: &str, answer: &Result<_, String>, status: Status| {
        assert!(
            is(answer, status),
            "{what}: {answer:?} where {status:?} was due"
        );
        statuses.push(status);
    };

    let (_, answer) = daemon.start_run("no_such_procedure").await;
    expect("an undeclared procedure", &answer, Status::Unprocessable);
    let stale = daemon
        .request(RequestKind::Start {
            procedure: procedure.to_owned(),
            run_id: 1,
            target_instance_id: report.instance_id ^ 1,
            descriptor_generation: report.descriptor_generation,
            start_by_mono_ns: d1fw_ee_calibration::monotonic_ns() + 250_000_000,
        })
        .await;
    expect("another provider instance", &stale, Status::StaleTarget);
    let late = daemon
        .request(RequestKind::Start {
            procedure: procedure.to_owned(),
            run_id: 1,
            target_instance_id: report.instance_id,
            descriptor_generation: report.descriptor_generation,
            start_by_mono_ns: d1fw_ee_calibration::monotonic_ns().saturating_sub(1),
        })
        .await;
    expect("past its start deadline", &late, Status::StaleTarget);

    let (run_id, answer) = daemon.start_run(procedure).await;
    expect("a start", &answer, Status::Ok);
    assert_eq!(
        answer.as_ref().map(|a| a.run_id).ok(),
        Some(run_id),
        "the answer names the run"
    );
    let running = |run: &Run| run.state == RunState::Running;
    daemon.until_run(run_id, "running", WAIT, running).await;
    let (_, again) = daemon.start_run(procedure).await;
    expect("a second start while a run stands", &again, Status::Refused);
    if descriptor.capabilities.openness {
        assert!(
            host.set(&SetRequest::openness(0.5)).await.is_err(),
            "a set while a run stands is refused"
        );
    }
    let aborted = daemon.abort().await;
    expect("an abort", &aborted, Status::Ok);
    assert_eq!(
        aborted.as_ref().map(|a| a.run_id).ok(),
        Some(run_id),
        "the abort names the run"
    );
    let run = daemon
        .until_run(run_id, "aborted", WAIT, |run| {
            run.state == RunState::Aborted
        })
        .await;
    assert!(run.report.error.is_some(), "an aborted run says why");
    let idle = daemon.abort().await;
    expect("an abort with nothing running", &idle, Status::Ok);

    let (run_id, answer) = daemon.start_run(procedure).await;
    expect("a start after an abort", &answer, Status::Ok);
    daemon.until_run(run_id, "running", WAIT, running).await;
    host.stop().await.expect("a stop is answered");
    let run = daemon
        .until_run(run_id, "aborted by a stop", WAIT, |run| {
            run.state == RunState::Aborted
        })
        .await;
    assert!(run.report.error.is_some(), "a run a stop ended says why");
    CalibrationConformance {
        procedures,
        statuses,
    }
}
