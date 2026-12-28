//! Tool availability policy shared by the native, wasm and integration tests.

use std::io::ErrorKind;
use std::process::Command;

/// Only an absent executable may skip a comparison, and only outside strict mode.
pub fn available(binary: &str) -> bool {
    available_probing(binary, "-V")
}

/// Whether `binary` is on `PATH`, judged by running it with `probe`, which
/// must succeed: `-V` for a program that prints its version, and `--help`
/// for one that has no version to print. Only an absent executable may skip
/// a comparison, and only outside strict mode.
pub fn available_probing(binary: &str, probe: &str) -> bool {
    match Command::new(binary).arg(probe).output() {
        Ok(output) => {
            assert!(
                output.status.success(),
                "`{binary} {probe}` failed: {output:?}"
            );
            true
        }
        Err(error) if error.kind() == ErrorKind::NotFound => {
            // A missing shebang interpreter or dynamic loader also yields ENOENT.
            if let Some(path) = std::env::var_os("PATH") {
                let name = format!("{binary}{}", std::env::consts::EXE_SUFFIX);
                if let Some(candidate) = std::env::split_paths(&path)
                    .map(|dir| dir.join(&name))
                    .find(|file| file.symlink_metadata().is_ok())
                {
                    panic!("cannot run `{binary}` at {}: {error}", candidate.display());
                }
            }
            assert!(
                std::env::var_os("DFT_ATPG_REQUIRE_ORACLES").is_none(),
                "required oracle `{binary}` is not on PATH (DFT_ATPG_REQUIRE_ORACLES is set)"
            );
            false
        }
        Err(error) => panic!("cannot run `{binary}`: {error}"),
    }
}
