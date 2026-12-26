//! Tool availability policy shared by the native, wasm and integration tests.

use std::io::ErrorKind;
use std::process::Command;

/// Only an absent executable may skip a comparison, and only outside strict mode.
pub fn available(binary: &str) -> bool {
    match Command::new(binary).arg("-V").output() {
        Ok(output) => {
            assert!(output.status.success(), "`{binary} -V` failed: {output:?}");
            true
        }
        Err(error) if error.kind() == ErrorKind::NotFound => {
            assert!(
                std::env::var_os("DFT_ATPG_REQUIRE_ORACLES").is_none(),
                "required oracle `{binary}` is not on PATH (DFT_ATPG_REQUIRE_ORACLES is set)"
            );
            false
        }
        Err(error) => panic!("cannot run `{binary}`: {error}"),
    }
}
