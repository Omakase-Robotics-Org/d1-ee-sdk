//! `d1fw-ee-manifest`: check a provider manifest (`omakase-ee-provider/1`),
//! alone or against the descriptor a provider announced, and check an
//! end-effector profile (`omakase.ee_profile.v1`, `profile check`), alone or
//! against the provider's descriptor and manifest.
//!
//! Exit status: 0 valid, 1 invalid, 2 a file that cannot be read or a
//! descriptor that is not one. A warning (JSON that d1-provisioning's
//! on-robot reader refuses, `reader_warnings`) is printed and leaves the
//! status as it is.

use std::{path::PathBuf, process::ExitCode};

use clap::{Parser, Subcommand};
use d1fw_ee_manifest::{
    DescriptorView, EeProfile, PROFILE_SCHEMA_JSON, ProviderManifest, SCHEMA_JSON, SIDES,
    install_path, reader_warnings,
};
use serde_json::Value;

/// The command line.
#[derive(Debug, Parser)]
#[command(
    version,
    about = "Checks D1 end-effector provider manifests (omakase-ee-provider/1)"
)]
struct Args {
    #[command(subcommand)]
    command: Command,
}

#[derive(Debug, Subcommand)]
enum Command {
    /// Validate a manifest: the JSON Schema, then the rules it cannot state.
    /// With --descriptor, also hold its models, joints and postures to a
    /// provider's announced descriptor.
    Check {
        /// The manifest, JSON.
        file: PathBuf,
        /// The answer of `GET /v1/end_effectors/{side}` (or a bare
        /// descriptor), JSON.
        #[arg(long)]
        descriptor: Option<PathBuf>,
    },
    /// Print the JSON Schema of omakase-ee-provider/1.
    Schema,
    /// End-effector profiles (omakase.ee_profile.v1).
    #[command(subcommand)]
    Profile(ProfileCommand),
}

#[derive(Debug, Subcommand)]
enum ProfileCommand {
    /// Validate a profile: the JSON Schema, then the rules it cannot state.
    /// With --descriptor, also hold its model, joints, tool and retarget
    /// ranges to the descriptor the provider announces with its built-in
    /// configuration; with --manifest, its model and closing directions to
    /// the provider's manifest.
    Check {
        /// The profile, JSON.
        file: PathBuf,
        /// The answer of `GET /v1/end_effectors/{side}` (or a bare
        /// descriptor), JSON.
        #[arg(long)]
        descriptor: Option<PathBuf>,
        /// The provider's manifest (omakase-ee-provider/1), JSON.
        #[arg(long)]
        manifest: Option<PathBuf>,
    },
    /// Print the JSON Schema of omakase.ee_profile.v1.
    Schema,
}

fn read_json(path: &PathBuf) -> Result<String, String> {
    std::fs::read_to_string(path).map_err(|error| format!("read {}: {error}", path.display()))
}

fn check(file: &PathBuf, descriptor: Option<&PathBuf>) -> ExitCode {
    let text = match read_json(file) {
        Ok(text) => text,
        Err(error) => {
            eprintln!("d1fw-ee-manifest: {error}");
            return ExitCode::from(2);
        }
    };
    for warning in reader_warnings(&text) {
        eprintln!("{}: warning: {warning}", file.display());
    }
    let manifest = match ProviderManifest::parse(&text) {
        Ok(manifest) => manifest,
        Err(invalid) => {
            eprintln!("{}: invalid", file.display());
            for problem in &invalid.0 {
                eprintln!("  {problem}");
            }
            return ExitCode::from(1);
        }
    };
    println!(
        "{}: valid {} {} ({} {}, {} model(s))",
        file.display(),
        manifest.id,
        manifest.version,
        manifest.package.name,
        manifest.package.arch,
        manifest.models.len()
    );
    for side in SIDES {
        if let (Ok(command), Ok(config)) =
            (manifest.command_for(side), manifest.config_path_for(side))
        {
            let config = config.unwrap_or_else(|| "none (the provider reads no file)".to_owned());
            println!("  side {side}: EE_PROVIDER_COMMAND={command}  config {config}");
        }
    }
    let Some(path) = descriptor else {
        return ExitCode::SUCCESS;
    };
    let view = match read_json(path).and_then(|text| {
        serde_json::from_str::<Value>(&text)
            .map_err(|error| format!("{}: not JSON: {error}", path.display()))
            .and_then(|value| DescriptorView::from_json(&value))
    }) {
        Ok(view) => view,
        Err(error) => {
            eprintln!("d1fw-ee-manifest: {error}");
            return ExitCode::from(2);
        }
    };
    match manifest.check_descriptor(&view) {
        Ok(matched) => {
            println!(
                "{}: the descriptor matches model {}",
                path.display(),
                matched.model
            );
            for (name, targets) in &matched.postures {
                println!("  posture {name}: {targets:?}");
            }
            ExitCode::SUCCESS
        }
        Err(invalid) => {
            eprintln!(
                "{}: the descriptor disagrees with the manifest",
                path.display()
            );
            for problem in &invalid.0 {
                eprintln!("  {problem}");
            }
            ExitCode::from(1)
        }
    }
}

/// Print `problems` under `heading` and return status 1.
fn refuse(heading: &str, problems: &[d1fw_ee_manifest::Problem]) -> ExitCode {
    eprintln!("{heading}");
    for problem in problems {
        eprintln!("  {problem}");
    }
    ExitCode::from(1)
}

fn check_profile(
    file: &PathBuf,
    descriptor: Option<&PathBuf>,
    manifest: Option<&PathBuf>,
) -> ExitCode {
    let text = match read_json(file) {
        Ok(text) => text,
        Err(error) => {
            eprintln!("d1fw-ee-manifest: {error}");
            return ExitCode::from(2);
        }
    };
    let profile = match EeProfile::parse(&text) {
        Ok(profile) => profile,
        Err(invalid) => return refuse(&format!("{}: invalid", file.display()), &invalid.0),
    };
    println!(
        "{}: valid {} {} ({} joint(s)); installs at <prefix>/{}",
        file.display(),
        d1fw_ee_manifest::PROFILE_SCHEMA_ID,
        profile.model,
        profile.joints.len(),
        install_path(&profile.model).unwrap_or_default()
    );
    let mut status = ExitCode::SUCCESS;
    if let Some(path) = descriptor {
        let view = match read_json(path).and_then(|text| {
            serde_json::from_str::<Value>(&text)
                .map_err(|error| format!("{}: not JSON: {error}", path.display()))
                .and_then(|value| DescriptorView::from_json(&value))
        }) {
            Ok(view) => view,
            Err(error) => {
                eprintln!("d1fw-ee-manifest: {error}");
                return ExitCode::from(2);
            }
        };
        match profile.check_descriptor(&view) {
            Ok(()) => println!(
                "{}: the descriptor agrees ({}, {} joint(s))",
                path.display(),
                view.model,
                view.joints.len()
            ),
            Err(invalid) => {
                status = refuse(
                    &format!(
                        "{}: the descriptor disagrees with the profile",
                        path.display()
                    ),
                    &invalid.0,
                );
            }
        }
    }
    if let Some(path) = manifest {
        let parsed = match read_json(path) {
            Ok(text) => ProviderManifest::parse(&text),
            Err(error) => {
                eprintln!("d1fw-ee-manifest: {error}");
                return ExitCode::from(2);
            }
        };
        let checked = match parsed {
            Ok(manifest) => profile.check_manifest(&manifest),
            Err(invalid) => {
                return refuse(&format!("{}: invalid manifest", path.display()), &invalid.0);
            }
        };
        match checked {
            Ok(()) => println!("{}: the manifest agrees", path.display()),
            Err(invalid) => {
                status = refuse(
                    &format!(
                        "{}: the manifest disagrees with the profile",
                        path.display()
                    ),
                    &invalid.0,
                );
            }
        }
    }
    status
}

fn main() -> ExitCode {
    match Args::parse().command {
        Command::Check { file, descriptor } => check(&file, descriptor.as_ref()),
        Command::Schema => {
            print!("{SCHEMA_JSON}");
            ExitCode::SUCCESS
        }
        Command::Profile(ProfileCommand::Check {
            file,
            descriptor,
            manifest,
        }) => check_profile(&file, descriptor.as_ref(), manifest.as_ref()),
        Command::Profile(ProfileCommand::Schema) => {
            print!("{PROFILE_SCHEMA_JSON}");
            ExitCode::SUCCESS
        }
    }
}
