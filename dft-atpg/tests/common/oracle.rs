//! Tool availability policy shared by the native, wasm and integration tests.

use std::fs::File;
use std::io::{self, ErrorKind, Read, Seek};
use std::process::{Command, ExitStatus, Stdio};
use std::sync::atomic::{AtomicUsize, Ordering};
use std::time::{Duration, Instant};

/// How long an availability probe may run.
const PROBE_BUDGET: Duration = Duration::from_secs(60);

/// Runs `command` until it exits or `budget` runs out, and returns its exit
/// status with what it wrote. A process out of budget is killed and reaped,
/// and the error is of the kind [`ErrorKind::TimedOut`]. Both streams go to
/// one file, so neither a talkative process nor a child it leaves behind can
/// keep the caller waiting.
pub fn output_within(command: &mut Command, budget: Duration) -> io::Result<(ExitStatus, Vec<u8>)> {
    static PROBES: AtomicUsize = AtomicUsize::new(0);
    let path = std::env::temp_dir().join(format!(
        "dft-atpg-probe-{}-{}",
        std::process::id(),
        PROBES.fetch_add(1, Ordering::Relaxed)
    ));
    let mut log = File::options()
        .read(true)
        .write(true)
        .create(true)
        .truncate(true)
        .open(&path)?;
    let result = (|| {
        let mut child = command
            .stdin(Stdio::null())
            .stdout(log.try_clone()?)
            .stderr(log.try_clone()?)
            .spawn()?;
        let deadline = Instant::now() + budget;
        let status = loop {
            match child.try_wait() {
                Ok(Some(status)) => break status,
                Ok(None) if Instant::now() < deadline => {
                    std::thread::sleep(Duration::from_millis(2));
                }
                ended => {
                    let _ = child.kill();
                    let _ = child.wait();
                    return Err(ended.err().unwrap_or_else(|| ErrorKind::TimedOut.into()));
                }
            }
        };
        let mut written = Vec::new();
        log.rewind()?;
        log.read_to_end(&mut written)?;
        Ok((status, written))
    })();
    // A leftover file in the temporary directory harms nothing.
    let _ = std::fs::remove_file(&path);
    result
}

/// Only an absent executable may skip a comparison, and only outside strict mode.
pub fn available(binary: &str) -> bool {
    available_probing(binary, "-V")
}

/// Whether `binary` is on `PATH`, judged by running it with `probe`, which
/// must succeed: `-V` for a program that prints its version, and `--help`
/// for one that has no version to print. Only an absent executable may skip
/// a comparison, and only outside strict mode.
pub fn available_probing(binary: &str, probe: &str) -> bool {
    match output_within(Command::new(binary).arg(probe), PROBE_BUDGET) {
        Ok((status, written)) => {
            assert!(
                status.success(),
                "`{binary} {probe}` failed ({status}): {}",
                String::from_utf8_lossy(&written)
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
