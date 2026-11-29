//! `d1-ee-test-provider`: the SDK's `TestProvider` (a simulated one-joint
//! gripper) served as a process on one side, until SIGTERM or SIGINT, or
//! until the runtime gives up on a stop that keeps failing (status 3).
//!
//! It prints every `set`, `joints` and `stop` call it receives to standard
//! output (`set-call <openness>`, `joints-call <targets>`,
//! `stop-call <n> ok|err`), for the tests that run it as a child.

use std::{
    process::ExitCode,
    sync::{Arc, atomic::Ordering},
    time::Duration,
};

use clap::{Parser, ValueEnum};
use d1fw_ee_provider::{
    EXIT_STOP_FAILED, FatalPolicy, ServeOptions, ServiceNames, ShmRoot, TestProvider,
    contract::{names, root},
};
use tracing::{error, info};

/// What every `stop` answers.
#[derive(Debug, Clone, Copy, PartialEq, Eq, ValueEnum)]
enum StopResult {
    /// Success.
    Ok,
    /// A device error.
    Err,
}

/// How a fatal ends the process.
#[derive(Debug, Clone, Copy, PartialEq, Eq, ValueEnum)]
enum FatalArg {
    /// `serve()`: the runtime exits with status 3 itself.
    Exit,
    /// `serve_with(.., FatalPolicy::Report)`: this program awaits the fatal
    /// beside its shutdown signal, cleans up, and returns status 3.
    Report,
}

/// The command line.
#[derive(Debug, Parser)]
#[command(
    version,
    about = "Serves a simulated one-joint gripper over end_effector.shm/1"
)]
struct Args {
    /// The arm side: `a` or `b`.
    #[arg(long, default_value = "a")]
    side: String,
    /// The shared-memory root d1-firmwared serves under.
    #[arg(long, default_value = root::DEFAULT_ROOT_PATH)]
    root: String,
    /// The shared-memory prefix.
    #[arg(long, default_value = root::DEFAULT_PREFIX)]
    prefix: String,
    /// The base of the side's services; unset, `omakase/ee/<side>`.
    #[arg(long)]
    service: Option<String>,
    /// How often the state is published, milliseconds.
    #[arg(long, default_value_t = 100)]
    state_period_ms: u64,
    /// What every `stop` answers (test only).
    #[arg(long, value_enum, default_value_t = StopResult::Ok)]
    stop_result: StopResult,
    /// How a fatal ends the process (test only).
    #[arg(long, value_enum, default_value_t = FatalArg::Exit)]
    fatal_policy: FatalArg,
}

#[tokio::main]
async fn main() -> ExitCode {
    tracing_subscriber::fmt()
        .with_env_filter(
            tracing_subscriber::EnvFilter::try_from_default_env()
                .unwrap_or_else(|_| tracing_subscriber::EnvFilter::new("info")),
        )
        .with_writer(std::io::stderr)
        .init();
    let args = Args::parse();
    let root = match ShmRoot::new(&args.root, &args.prefix) {
        Ok(root) => root,
        Err(error) => {
            eprintln!("d1-ee-test-provider: {error}");
            return ExitCode::from(2);
        }
    };
    let base = args
        .service
        .clone()
        .unwrap_or_else(|| names::default_base(&args.side));
    let names = match ServiceNames::new(&base) {
        Ok(names) => names,
        Err(error) => {
            eprintln!("d1-ee-test-provider: --service: {error}");
            return ExitCode::from(2);
        }
    };
    let mut options = ServeOptions::new(root, names);
    options.node_name = format!("test-provider-{}", args.side);
    options.state_period = Duration::from_millis(args.state_period_ms.clamp(1, 1000));
    let provider = TestProvider::default();
    let record = provider.record();
    record.print_calls.store(true, Ordering::Relaxed);
    record
        .fail_stops
        .store(args.stop_result == StopResult::Err, Ordering::Relaxed);
    let provider = Arc::new(provider);
    let served = match args.fatal_policy {
        FatalArg::Exit => d1fw_ee_provider::serve(provider, options).await,
        FatalArg::Report => {
            d1fw_ee_provider::serve_with(provider, options, FatalPolicy::Report).await
        }
    };
    let handle = match served {
        Ok(handle) => handle,
        Err(error) => {
            eprintln!("d1-ee-test-provider: {error}");
            return ExitCode::FAILURE;
        }
    };
    let mut terminate = tokio::signal::unix::signal(tokio::signal::unix::SignalKind::terminate())
        .expect("install the SIGTERM handler");
    tokio::select! {
        _ = terminate.recv() => ExitCode::SUCCESS,
        _ = tokio::signal::ctrl_c() => ExitCode::SUCCESS,
        fatal = handle.fatal() => {
            error!(?fatal, "the provider stops");
            drop(handle);
            info!("test provider stopped after a fatal");
            ExitCode::from(EXIT_STOP_FAILED)
        }
    }
}
