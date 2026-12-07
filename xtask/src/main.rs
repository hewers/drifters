//! Repository automation.
//!
//! Run via the cargo alias in `.cargo/config.toml`:
//!
//! ```text
//! cargo xtask proto           # regenerate the bindings, copy the schemas into drifters-proto
//! cargo xtask proto --check   # verify the checked-in output is up to date
//! cargo xtask licenses        # deploy LICENSE into every crate
//! cargo xtask licenses --check# verify each copy matches the root
//! cargo xtask agreement DIR   # compare the firmware builds' reports in DIR
//! cargo xtask measure         # measure, and rewrite the README's measured tables
//! cargo xtask measure --check # measure, and fail if a table would change
//! cargo xtask spelling        # every word in the American dictionary or spelling.txt,
//!                             # and every number written the American way
//! cargo xtask spelling --list # the unknown words alone
//! ```
//!
//! This crate is host-only and build-time. Nothing here is reachable from
//! `drifters-core` or `drifters-eskf`, so its dependency tree never reaches a
//! firmware image — verify with `cargo tree -p drifters-core`.

use std::path::{Path, PathBuf};
use std::process::ExitCode;

mod agreement;
mod licenses;
mod measure;
mod proto;
mod spelling;

fn main() -> ExitCode {
    let args: Vec<String> = std::env::args().skip(1).collect();
    let (task, flags) = match args.split_first() {
        Some((task, rest)) => (task.as_str(), rest),
        None => {
            usage();
            return ExitCode::FAILURE;
        }
    };
    let check = flags.iter().any(|f| f == "--check");

    let result = match task {
        "proto" => proto::run(check),
        "licenses" => licenses::run(check),
        "agreement" => agreement::run(flags),
        "measure" => measure::run(flags),
        "spelling" => spelling::run(flags),
        other => {
            eprintln!("unknown task: {other}\n");
            usage();
            return ExitCode::FAILURE;
        }
    };

    match result {
        Ok(()) => ExitCode::SUCCESS,
        Err(e) => {
            eprintln!("error: {e}");
            ExitCode::FAILURE
        }
    }
}

fn usage() {
    eprintln!(
        "tasks:\n  \
         proto [--check]     regenerate bindings and copy schemas, or verify both are current\n  \
         licenses [--check]  deploy LICENSE into every crate, or verify the copies\n  \
         agreement DIR       compare the reports of cortex-m-harness/check-core.sh\n  \
         measure [--check] [--reuse-logs] [--machine TEXT]\n  \
                             measure, and rewrite the README's measured tables\n  \
         spelling [--list]   check every word against aspell's en_US dictionary and spelling.txt"
    );
}

/// The repository root, derived from this crate's manifest rather than the
/// current directory, so the task works from anywhere in the tree.
fn repo_root() -> PathBuf {
    Path::new(env!("CARGO_MANIFEST_DIR"))
        .parent()
        .expect("xtask lives one level below the repo root")
        .to_path_buf()
}
