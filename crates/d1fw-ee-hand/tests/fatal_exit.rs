//! A9b-r: the SDK's hand main (`d1fw_ee_hand::app::main`) as a child
//! process, with a hand whose disable always fails. The runtime gives up
//! after six barrier attempts under `FatalPolicy::Report`; the main takes the
//! fatal, runs its cleanup (no shared-memory resource of it is left) and
//! exits with status 3.
//!
//! This file has its own `main` (`harness = false`): run with
//! `D1FW_EE_HAND_FATAL_CHILD=1` it is the hand provider process, otherwise
//! it is the test and runs itself as that child.

use std::{
    process::{Command, ExitCode, Stdio},
    time::{Duration, Instant},
};

use d1fw_canfd::CanFdBus;
use d1fw_ee_hand::{
    HandFacts, HandLink, HandSample, Side,
    app::{self, HandDevice},
    link::{CommandsWaiting, ReadError},
    sim::SimBus,
};
use d1fw_ee_provider::{ErrorKind, ProviderError, ShmRoot, Tool};

const CHILD: &str = "D1FW_EE_HAND_FATAL_CHILD";

/// A two-axis hand that answers every probe and every motion, but whose
/// disable is never acknowledged.
struct FailingStopHand;

struct FailingStopLink;

impl HandLink for FailingStopLink {
    fn probe(&mut self) -> bool {
        true
    }
    fn enable(&mut self) -> Result<(), ProviderError> {
        Ok(())
    }
    fn disable(&mut self) -> Result<(), ProviderError> {
        Err(ProviderError::new(
            ErrorKind::Device,
            "the disable was not acknowledged",
        ))
    }
    fn set_fractions(&mut self, _axes: &[f64]) -> Result<(), ProviderError> {
        println!("motion");
        Ok(())
    }
    fn set_closedness(&mut self, _closed: f64) -> Result<(), ProviderError> {
        println!("motion");
        Ok(())
    }
    fn sample(&mut self) -> Result<HandSample, ReadError> {
        Ok(HandSample {
            positions: vec![0.0, 0.0],
            positions_wire: vec![0, 0],
            enabled: vec![false, false],
            ..HandSample::default()
        })
    }
}

impl HandDevice for FailingStopHand {
    type Link = FailingStopLink;

    fn facts(&self) -> HandFacts {
        HandFacts {
            driver: "failing-stop-hand",
            model: "test/failing-stop",
            axes: &["one", "two"],
            max_command_hz: None,
            features: &[],
            tool: Tool {
                mass_kg: 0.1,
                com_mm: [0.0; 3],
                inertia: [0.0; 6],
                tcp_xyz_mm: [0.0; 3],
                tcp_rpy_deg: [0.0; 3],
            },
            openness: d1fw_ee_hand::state::open_from_closed,
            force: None,
        }
    }

    fn probe_first(&self, _side: Side) -> u16 {
        1
    }

    fn open(&self, _bus: Box<dyn CanFdBus>, _node: u16, _waiting: CommandsWaiting) -> Self::Link {
        FailingStopLink
    }

    fn simulated(&self, _node: u16) -> Box<dyn CanFdBus> {
        Box::new(SimBus::new(|_| Vec::new()))
    }
}

/// `line` without its ANSI escape sequences (the log's colours).
fn plain(line: &str) -> String {
    let mut out = String::with_capacity(line.len());
    let mut chars = line.chars();
    while let Some(c) = chars.next() {
        if c == '\u{1b}' {
            for c in chars.by_ref() {
                if c.is_ascii_alphabetic() {
                    break;
                }
            }
        } else {
            out.push(c);
        }
    }
    out
}

/// What is left under `root`: its files below the root directory and its
/// `/dev/shm` segments. iceoryx2's global node-id counter
/// (`*.global_mgmt`) is kept by design and not counted.
fn leftovers(root: &ShmRoot) -> Vec<String> {
    fn walk(dir: &std::path::Path, out: &mut Vec<String>) {
        for entry in std::fs::read_dir(dir).into_iter().flatten().flatten() {
            let path = entry.path();
            if path.is_dir() {
                walk(&path, out);
            } else {
                out.push(path.display().to_string());
            }
        }
    }
    let mut out = Vec::new();
    walk(std::path::Path::new(root.root_path()), &mut out);
    for entry in std::fs::read_dir("/dev/shm")
        .into_iter()
        .flatten()
        .flatten()
    {
        let name = entry.file_name().to_string_lossy().into_owned();
        if name.starts_with(root.prefix()) && !name.ends_with(".global_mgmt") {
            out.push(format!("/dev/shm/{name}"));
        }
    }
    out
}

fn test() {
    let root = ShmRoot::scratch();
    let started = Instant::now();
    let mut child = Command::new(std::env::current_exe().expect("this test's binary"))
        .args(["--side", "a", "--sim", "--state-period-ms", "50"])
        .args(["--root", root.root_path(), "--prefix", root.prefix()])
        .env(CHILD, "1")
        .env("RUST_LOG", "info")
        .stdout(Stdio::piped())
        .stderr(Stdio::piped())
        .spawn()
        .expect("start the hand provider");
    // Killed past the deadline, so a provider that never ends fails the test.
    while child.try_wait().expect("poll the hand provider").is_none() {
        if started.elapsed() > Duration::from_secs(20) {
            let _ = child.kill();
            break;
        }
        std::thread::sleep(Duration::from_millis(20));
    }
    let output = child
        .wait_with_output()
        .expect("wait for the hand provider");
    let stderr: Vec<String> = String::from_utf8_lossy(&output.stderr)
        .lines()
        .map(plain)
        .collect();
    let stdout = String::from_utf8_lossy(&output.stdout).to_string();
    assert_eq!(
        output.status.code(),
        Some(3),
        "exit status; stderr: {stderr:#?}"
    );
    let attempts = stderr
        .iter()
        .filter(|line| line.contains("stop barrier attempt"))
        .count();
    assert_eq!(attempts, 6, "attempt lines: {stderr:#?}");
    assert!(
        stderr
            .iter()
            .any(|line| line.contains("the provider stops") && line.contains("attempts: 6")),
        "the fatal taken by the main: {stderr:#?}"
    );
    // The cleanup, seen in its effect: no shared-memory resource of the
    // child outlives it (nothing else uses this root), where a process that
    // exits without its destructors leaves them.
    let left = leftovers(&root);
    assert!(
        left.is_empty(),
        "resources the hand main left behind: {left:#?}"
    );
    assert!(
        !stdout.contains("motion"),
        "a motion reached the hand: {stdout}"
    );
    println!("test a9b_r_the_hand_main_takes_the_fatal_and_exits_three ... ok");
}

fn main() -> ExitCode {
    if std::env::var_os(CHILD).is_some() {
        return app::main(FailingStopHand);
    }
    test();
    ExitCode::SUCCESS
}
