//! The fatal handoff across a process boundary, with `d1-ee-test-provider`
//! as the child: a provider whose `stop()` always fails makes six barrier
//! attempts and no motion call, and its process ends with status 3; one
//! whose stops succeed ends with status 0 on SIGTERM, as before.

use std::{
    io::{BufRead, BufReader},
    process::{Child, Command, ExitStatus, Stdio},
    sync::{Arc, Mutex},
    thread::JoinHandle,
    time::{Duration, Instant},
};

use d1fw_ee_harness::{Host, HostErrorKind, HostSettings, SetRequest};
use d1fw_ee_provider::{ShmRoot, contract::clock::wall_clock_us};

const WAIT: Duration = Duration::from_secs(10);

/// A child `d1-ee-test-provider` with its output lines collected.
struct ProviderChild {
    child: Child,
    stdout: Arc<Mutex<Vec<String>>>,
    stderr: Arc<Mutex<Vec<String>>>,
    readers: Vec<JoinHandle<()>>,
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

fn collect(
    stream: impl std::io::Read + Send + 'static,
) -> (Arc<Mutex<Vec<String>>>, JoinHandle<()>) {
    let lines = Arc::new(Mutex::new(Vec::new()));
    let sink = Arc::clone(&lines);
    let reader = std::thread::spawn(move || {
        for line in BufReader::new(stream).lines().map_while(Result::ok) {
            sink.lock().unwrap().push(plain(&line));
        }
    });
    (lines, reader)
}

impl ProviderChild {
    fn start(root: &ShmRoot, args: &[&str]) -> Self {
        let mut child = Command::new(env!("CARGO_BIN_EXE_d1-ee-test-provider"))
            .args(["--side", "a", "--state-period-ms", "50"])
            .args(args)
            .args(["--root", root.root_path(), "--prefix", root.prefix()])
            .env("RUST_LOG", "info")
            .stdout(Stdio::piped())
            .stderr(Stdio::piped())
            .spawn()
            .expect("start d1-ee-test-provider");
        let (stdout, out_reader) = collect(child.stdout.take().unwrap());
        let (stderr, err_reader) = collect(child.stderr.take().unwrap());
        Self {
            child,
            stdout,
            stderr,
            readers: vec![out_reader, err_reader],
        }
    }

    fn wait(mut self) -> (ExitStatus, Vec<String>, Vec<String>) {
        let deadline = Instant::now() + WAIT;
        let status = loop {
            if let Some(status) = self.child.try_wait().unwrap() {
                break status;
            }
            if Instant::now() > deadline {
                let _ = self.child.kill();
                panic!(
                    "the provider did not exit; stderr: {:?}",
                    self.stderr.lock().unwrap()
                );
            }
            std::thread::sleep(Duration::from_millis(10));
        };
        for reader in self.readers.drain(..) {
            reader.join().unwrap();
        }
        let stdout = self.stdout.lock().unwrap().clone();
        let stderr = self.stderr.lock().unwrap().clone();
        (status, stdout, stderr)
    }

    /// Wait until the child printed `line`.
    async fn until_line(&self, line: &str) {
        let deadline = Instant::now() + WAIT;
        while !self.stdout.lock().unwrap().iter().any(|seen| seen == line) {
            assert!(
                Instant::now() < deadline,
                "no {line:?} from the child: {:?}",
                self.stdout.lock().unwrap()
            );
            tokio::time::sleep(Duration::from_millis(5)).await;
        }
    }

    fn terminate(self) -> (ExitStatus, Vec<String>, Vec<String>) {
        let pid = self.child.id().to_string();
        assert!(
            Command::new("kill")
                .args(["-TERM", &pid])
                .status()
                .unwrap()
                .success()
        );
        self.wait()
    }
}

fn attempt_lines(stderr: &[String]) -> Vec<&String> {
    stderr
        .iter()
        .filter(|line| line.contains("stop barrier attempt"))
        .collect()
}

fn stop_calls(stdout: &[String]) -> usize {
    stdout
        .iter()
        .filter(|line| line.starts_with("stop-call "))
        .count()
}

fn motion_calls(stdout: &[String]) -> Vec<&String> {
    stdout
        .iter()
        .filter(|line| line.starts_with("joints-call") || line.starts_with("set-call"))
        .collect()
}

/// The checks A9b and A9b-dup share: six attempt lines numbered 1..6, the
/// fatal line with `attempts=6`, no motion call, status 3.
fn assert_six_attempts_and_status_three(status: ExitStatus, stdout: &[String], stderr: &[String]) {
    assert_eq!(status.code(), Some(3), "exit status; stderr: {stderr:?}");
    let attempts = attempt_lines(stderr);
    assert_eq!(attempts.len(), 6, "attempt lines: {stderr:?}");
    for (index, line) in attempts.iter().enumerate() {
        assert!(
            line.contains(&format!("stop barrier attempt {}/6 failed", index + 1)),
            "{line}"
        );
    }
    assert!(
        stderr
            .iter()
            .any(|line| line.contains("ERROR") && line.contains("attempts=6")),
        "the fatal line: {stderr:?}"
    );
    assert!(motion_calls(stdout).is_empty(), "motion calls: {stdout:?}");
}

/// A9b: `--stop-result err` under the default policy (`serve()`): six
/// attempts, no motion, heartbeats end, status 3.
#[tokio::test(flavor = "multi_thread")]
async fn a9b_a_stop_that_always_fails_ends_the_process_with_status_three() {
    let root = ShmRoot::scratch();
    let host = Host::start(HostSettings::new("a", root.clone()));
    let child = ProviderChild::start(&root, &["--stop-result", "err"]);
    let (status, stdout, stderr) = tokio::task::spawn_blocking(move || child.wait())
        .await
        .unwrap();
    assert_six_attempts_and_status_three(status, &stdout, &stderr);
    // Nothing else was sent to it: every stop it received is an attempt.
    assert_eq!(stop_calls(&stdout), 6, "{stdout:?}");
    host.until("the side to become unavailable", WAIT, |host| {
        !host.available()
    })
    .await;
}

/// A9b-dup: three extra stop generations and three extra stop requests
/// during the backoff change neither the attempt count nor the status; a
/// restarted instance receives exactly one `stop()` call, its start stop,
/// before its first motion call.
#[tokio::test(flavor = "multi_thread")]
async fn a9b_dup_extra_stops_during_the_backoff_add_no_attempt() {
    let root = ShmRoot::scratch();
    let host = Host::start(HostSettings::new("a", root.clone()));
    let child = ProviderChild::start(&root, &["--stop-result", "err"]);
    host.until_available(WAIT).await;
    let mut requests_delivered = 0;
    for _ in 0..3 {
        // A raised generation (an early stop) and a stop request (a
        // command stop), as the daemon sends them.
        match host.stop().await {
            Err(error) if error.kind == HostErrorKind::Unavailable => {}
            _ => requests_delivered += 1,
        }
        tokio::time::sleep(Duration::from_millis(20)).await;
    }
    let (status, stdout, stderr) = tokio::task::spawn_blocking(move || child.wait())
        .await
        .unwrap();
    assert_six_attempts_and_status_three(status, &stdout, &stderr);
    assert_eq!(requests_delivered, 3, "the stop requests reached it");
    assert_eq!(
        stop_calls(&stdout) - 6,
        3 + requests_delivered,
        "stops besides the attempts are the early and command stops: {stdout:?}"
    );

    host.until("the side to become unavailable", WAIT, |host| {
        !host.available()
    })
    .await;
    // The restart (as systemd restarts the unit), with stops that succeed.
    let restarted = ProviderChild::start(&root, &["--stop-result", "ok"]);
    host.until("the restarted provider", WAIT, |host| host.available())
        .await;
    // It has taken the daemon's `control`, with the generations raised
    // while it was away, before it is commanded.
    restarted.until_line("daemon-presence true").await;
    host.set(&SetRequest::openness(0.5))
        .await
        .expect("the restarted provider drives");
    host.joints(vec![0.4], wall_clock_us())
        .await
        .expect("joint targets taken");
    tokio::time::sleep(Duration::from_millis(200)).await;
    let (status, stdout, _) = tokio::task::spawn_blocking(move || restarted.terminate())
        .await
        .unwrap();
    assert!(status.success(), "{status}");
    // Its only stop before its first motion is the runtime's start stop:
    // the generations raised while it was away are its baseline. A stale
    // runtime that acted on them would add a stop call here.
    let calls: Vec<&String> = stdout
        .iter()
        .filter(|line| line.contains("-call "))
        .collect();
    let first_motion = calls
        .iter()
        .position(|line| line.starts_with("set-call") || line.starts_with("joints-call"))
        .expect("motion after the restart");
    assert_eq!(
        calls[..first_motion],
        ["stop-call 1 ok"],
        "the calls before the restarted provider's first motion: {stdout:?}"
    );
}

/// What is left under `root` once every participant is gone: its files
/// below the root directory and its `/dev/shm` segments. iceoryx2's global
/// node-id counter (`*.global_mgmt`) is kept by design and not counted.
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

/// The same fatal under `--fatal-policy report`: the app's own select
/// takes it, runs its cleanup, and returns status 3. The cleanup is seen in
/// its effect: no shared-memory resource of the child outlives it (with no
/// host on the root, every one there is the child's), where under `serve()`
/// the process exits without its destructors and leaves them.
#[tokio::test(flavor = "multi_thread")]
async fn a9b_report_policy_runs_the_cleanup_and_exits_three() {
    let root = ShmRoot::scratch();
    let child = ProviderChild::start(&root, &["--stop-result", "err", "--fatal-policy", "report"]);
    let (status, stdout, stderr) = tokio::task::spawn_blocking(move || child.wait())
        .await
        .unwrap();
    assert_eq!(status.code(), Some(3), "{stderr:?}");
    assert_eq!(attempt_lines(&stderr).len(), 6, "{stderr:?}");
    assert!(motion_calls(&stdout).is_empty());
    let left = leftovers(&root);
    assert!(
        left.is_empty(),
        "resources the child left behind: {left:#?}; stderr: {stderr:?}"
    );
}

/// A9c: with stops that succeed, SIGTERM ends the process with status 0, as
/// before.
#[tokio::test(flavor = "multi_thread")]
async fn a9c_sigterm_still_ends_with_status_zero() {
    let root = ShmRoot::scratch();
    let host = Host::start(HostSettings::new("a", root.clone()));
    let child = ProviderChild::start(&root, &["--stop-result", "ok"]);
    host.until_available(WAIT).await;
    host.stop().await.expect("a stop is answered");
    let (status, _, stderr) = tokio::task::spawn_blocking(move || child.terminate())
        .await
        .unwrap();
    assert!(status.success(), "{status}: {stderr:?}");
    assert!(attempt_lines(&stderr).is_empty());
}
