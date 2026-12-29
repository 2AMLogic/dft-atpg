//! Writes a set of files into one directory, all of them or none.

use std::fs::{self, File, OpenOptions};
use std::io::{self, ErrorKind, Write as _};
use std::path::{Path, PathBuf};

#[cfg(windows)]
const WRITER_LOCK_FILE: &str = ".dft-atpg-write.lock";

/// One file on its way into the directory.
struct Entry {
    target: PathBuf,
    staged: PathBuf,
    backup: PathBuf,
    /// The file that was at `target` is now at `backup`.
    backed_up: bool,
    /// The new content is now at `target`.
    placed: bool,
}

/// Writes every `(name, content)` of `files` into `dir`, replacing files of
/// those names. On an error the directory is left as it was found: every
/// content is first staged, each replaced file is kept until all are in
/// place, and both are undone on failure. Staged and replaced files live in
/// a directory this call creates inside `dir`, so no other file is in their
/// way. Calls for one directory, from this or another process, run one at a
/// time, so the files left are all of one call. A process killed part way is
/// not covered.
pub(crate) fn write_all(dir: &Path, input: &Path, files: &[(&str, String)]) -> Result<(), String> {
    loop {
        let created = match fs::create_dir(dir) {
            Ok(()) => true,
            Err(error) if error.kind() == ErrorKind::AlreadyExists && dir.is_dir() => false,
            Err(error) => return Err(format!("cannot create {}: {error}", dir.display())),
        };
        let (outcome, held) = match lock(dir) {
            Ok(Some(held)) => (write_locked(dir, input, files), Some(held)),
            // A failed writer removed the directory it had created.
            Ok(None) => continue,
            Err(error) => (Err(format!("cannot lock {}: {error}", dir.display())), None),
        };
        // On Windows, closing the handle removes the lock file. A writer
        // that acquires the lock next makes the directory nonempty again.
        #[cfg(not(unix))]
        drop(held);
        if outcome.is_err() && created {
            let _ = fs::remove_dir(dir);
        }
        // On Unix, remove the empty directory while still holding its lock.
        #[cfg(unix)]
        drop(held);
        return outcome;
    }
}

/// Holds exclusive access until the handle closes. `None` means to retry
/// directory creation because the directory disappeared or was replaced.
#[cfg(unix)]
fn lock(dir: &Path) -> io::Result<Option<File>> {
    use std::os::unix::fs::MetadataExt as _;

    let handle = match File::open(dir) {
        Ok(handle) => handle,
        Err(error) if error.kind() == ErrorKind::NotFound => return Ok(None),
        Err(error) => return Err(error),
    };
    handle.lock()?;
    let held = handle.metadata()?;
    match fs::metadata(dir) {
        Ok(found) if (found.dev(), found.ino()) == (held.dev(), held.ino()) => Ok(Some(handle)),
        Ok(_) => Ok(None),
        Err(error) if error.kind() == ErrorKind::NotFound => Ok(None),
        Err(error) => Err(error),
    }
}

#[cfg(windows)]
fn lock(dir: &Path) -> io::Result<Option<File>> {
    use std::os::windows::fs::OpenOptionsExt as _;
    use std::thread;
    use std::time::Duration;

    // Win32 CreateFileW flags and sharing error.
    const FILE_FLAG_DELETE_ON_CLOSE: u32 = 0x0400_0000;
    const FILE_FLAG_OPEN_REPARSE_POINT: u32 = 0x0020_0000;
    const ERROR_SHARING_VIOLATION: i32 = 32;

    let path = dir.join(WRITER_LOCK_FILE);
    loop {
        // Exclusive creation grants the lock. Closing the handle releases
        // it and removes the file together, so waiters contend on the name.
        let error = match OpenOptions::new()
            .write(true)
            .create_new(true)
            .share_mode(0)
            .custom_flags(FILE_FLAG_DELETE_ON_CLOSE)
            .open(&path)
        {
            Ok(handle) => return Ok(Some(handle)),
            Err(error) if error.kind() == ErrorKind::NotFound => return Ok(None),
            Err(error) => error,
        };
        if error.raw_os_error() != Some(ERROR_SHARING_VIOLATION) {
            if error.kind() != ErrorKind::AlreadyExists {
                return Err(error);
            }
            // CREATE_NEW also reports an unrelated file at this name. Only
            // wait for an open handle that denies sharing. Inspect a link
            // itself so a dangling link is treated as an occupied name.
            match OpenOptions::new()
                .read(true)
                .custom_flags(FILE_FLAG_OPEN_REPARSE_POINT)
                .open(&path)
            {
                Err(probe) if probe.kind() == ErrorKind::NotFound => continue,
                Err(probe) if probe.raw_os_error() == Some(ERROR_SHARING_VIOLATION) => {}
                _ => return Err(error),
            }
        }
        thread::sleep(Duration::from_millis(10));
    }
}

#[cfg(not(any(unix, windows)))]
fn lock(_dir: &Path) -> io::Result<Option<File>> {
    Err(ErrorKind::Unsupported.into())
}

/// Creates the directory of this call's staged and replaced files.
fn transaction_dir(dir: &Path) -> Result<PathBuf, String> {
    let mut attempt = 0_u32;
    loop {
        let path = dir.join(format!(".dft-atpg-txn-{}-{attempt}", std::process::id()));
        match fs::create_dir(&path) {
            Ok(()) => return Ok(path),
            // Left by a killed process, or not ours at all.
            Err(error) if error.kind() == ErrorKind::AlreadyExists && attempt < 1000 => {
                attempt += 1;
            }
            Err(error) => return Err(format!("cannot create {}: {error}", path.display())),
        }
    }
}

/// [`write_all`] once the lock is held.
fn write_locked(dir: &Path, input: &Path, files: &[(&str, String)]) -> Result<(), String> {
    let transaction = transaction_dir(dir)?;
    let mut entries: Vec<Entry> = files
        .iter()
        .map(|(name, _)| Entry {
            target: dir.join(name),
            staged: transaction.join(format!("{name}.new")),
            backup: transaction.join(format!("{name}.old")),
            backed_up: false,
            placed: false,
        })
        .collect();

    let outcome = stage(&entries, input, files).and_then(|()| commit(&mut entries));
    let outcome = match outcome {
        Ok(()) => {
            for entry in entries.iter().filter(|entry| entry.backed_up) {
                // The outputs are complete; a leftover backup is harmless.
                let _ = fs::remove_file(&entry.backup);
            }
            Ok(())
        }
        Err(mut message) => {
            for entry in &entries {
                let undone = if entry.backed_up {
                    fs::rename(&entry.backup, &entry.target)
                } else if entry.placed {
                    fs::remove_file(&entry.target)
                } else {
                    Ok(())
                };
                if let Err(error) = undone {
                    message.push_str(&format!(
                        "; cannot restore {}: {error}",
                        entry.target.display()
                    ));
                }
                let _ = fs::remove_file(&entry.staged);
            }
            Err(message)
        }
    };
    // Fails, and keeps the directory, if a backup could not be restored.
    let _ = fs::remove_dir(&transaction);
    outcome
}

/// Writes every content to its staging file.
fn stage(entries: &[Entry], input: &Path, files: &[(&str, String)]) -> Result<(), String> {
    let input = fs::canonicalize(input).ok();
    for (entry, (_, content)) in entries.iter().zip(files) {
        let failed = |error| format!("cannot write {}: {error}", entry.target.display());
        if input.is_some() && fs::canonicalize(&entry.target).ok() == input {
            return Err(format!(
                "{} is the input file, which is not replaced",
                entry.target.display()
            ));
        }
        let mut file = OpenOptions::new()
            .write(true)
            .create_new(true)
            .open(&entry.staged)
            .map_err(failed)?;
        file.write_all(content.as_bytes()).map_err(failed)?;
        file.sync_all().map_err(failed)?;
    }
    Ok(())
}

/// Moves every staged file to its target, keeping what was there.
fn commit(entries: &mut [Entry]) -> Result<(), String> {
    for entry in entries {
        let target = entry.target.display().to_string();
        let failed = |error| format!("cannot write {target}: {error}");
        match fs::symlink_metadata(&entry.target) {
            Ok(found) if found.is_dir() => {
                return Err(format!("cannot write {target}: it is a directory"));
            }
            Ok(_) => {
                fs::rename(&entry.target, &entry.backup).map_err(failed)?;
                entry.backed_up = true;
            }
            Err(error) if error.kind() == ErrorKind::NotFound => {}
            Err(error) => return Err(failed(error)),
        }
        fs::rename(&entry.staged, &entry.target).map_err(failed)?;
        entry.placed = true;
    }
    Ok(())
}

#[cfg(all(test, any(unix, windows)))]
mod tests {
    use std::sync::mpsc;
    use std::thread;
    use std::time::Duration;

    use super::*;

    /// A fresh directory, removed when dropped.
    struct Scratch(PathBuf);

    impl Scratch {
        fn new(name: &str) -> Self {
            let path =
                std::env::temp_dir().join(format!("dft-atpg-output-{name}-{}", std::process::id()));
            let _ = fs::remove_dir_all(&path);
            fs::create_dir(&path).expect("a new scratch directory");
            Self(path)
        }
    }

    impl Drop for Scratch {
        fn drop(&mut self) {
            let _ = fs::remove_dir_all(&self.0);
        }
    }

    #[test]
    fn files_named_like_backups_are_left_alone() {
        let scratch = Scratch::new("collision");
        let dir = &scratch.0;
        let pid = std::process::id();
        let other = dir.join(format!(".a.old-{pid}"));
        let taken = dir.join(format!(".dft-atpg-txn-{pid}-0"));
        fs::write(&other, "unrelated").unwrap();
        fs::create_dir(&taken).unwrap();
        fs::write(taken.join("a.old"), "unrelated").unwrap();
        fs::write(dir.join("a"), "earlier").unwrap();
        fs::create_dir(dir.join("b")).unwrap();
        let files = [("a", "new".to_owned()), ("b", "new".to_owned())];
        let input = dir.join("input");

        // The second file cannot be written, then it can.
        write_all(dir, &input, &files).unwrap_err();
        assert_eq!(fs::read_to_string(dir.join("a")).unwrap(), "earlier");
        fs::remove_dir(dir.join("b")).unwrap();
        write_all(dir, &input, &files).unwrap();

        assert_eq!(fs::read_to_string(dir.join("a")).unwrap(), "new");
        assert_eq!(fs::read_to_string(&other).unwrap(), "unrelated");
        assert_eq!(
            fs::read_to_string(taken.join("a.old")).unwrap(),
            "unrelated"
        );
        assert_eq!(fs::read_dir(dir).unwrap().count(), 4);
    }

    #[test]
    fn a_writer_waits_for_the_directory() {
        let scratch = Scratch::new("lock");
        let dir = scratch.0.clone();
        let held = lock(&dir).unwrap().unwrap();
        let (done, finished) = mpsc::channel();
        let writer = thread::spawn({
            let dir = dir.clone();
            move || {
                let files = [("a", "new".to_owned())];
                done.send(write_all(&dir, &dir.join("input"), &files))
                    .unwrap();
            }
        });
        assert!(finished.recv_timeout(Duration::from_millis(200)).is_err());
        assert!(!dir.join("a").exists());
        drop(held);
        finished.recv().unwrap().unwrap();
        writer.join().unwrap();
        assert_eq!(fs::read_to_string(dir.join("a")).unwrap(), "new");
        assert_eq!(fs::read_dir(dir).unwrap().count(), 1);
    }

    #[cfg(windows)]
    #[test]
    fn an_existing_lock_path_is_preserved() {
        let scratch = Scratch::new("lock-collision");
        let path = scratch.0.join(WRITER_LOCK_FILE);
        fs::write(&path, "unrelated").unwrap();
        assert!(lock(&scratch.0).is_err());
        assert_eq!(fs::read_to_string(path).unwrap(), "unrelated");
    }
}
