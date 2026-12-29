//! Writes a set of files into one directory, all of them or none.

use std::fs::{self, OpenOptions};
use std::io::{ErrorKind, Write as _};
use std::path::{Path, PathBuf};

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
/// content is first staged beside its target, each replaced file is kept
/// until all are in place, and both are undone on failure. A process killed
/// part way is not covered.
pub(crate) fn write_all(dir: &Path, input: &Path, files: &[(&str, String)]) -> Result<(), String> {
    let created = match fs::create_dir(dir) {
        Ok(()) => true,
        Err(error) if error.kind() == ErrorKind::AlreadyExists && dir.is_dir() => false,
        Err(error) => return Err(format!("cannot create {}: {error}", dir.display())),
    };
    let tag = std::process::id();
    let mut entries: Vec<Entry> = files
        .iter()
        .map(|(name, _)| Entry {
            target: dir.join(name),
            staged: dir.join(format!(".{name}.new-{tag}")),
            backup: dir.join(format!(".{name}.old-{tag}")),
            backed_up: false,
            placed: false,
        })
        .collect();

    let mut staged = 0;
    let outcome = stage(&entries, input, files, &mut staged).and_then(|()| commit(&mut entries));
    match outcome {
        Ok(()) => {
            for entry in entries.iter().filter(|entry| entry.backed_up) {
                // The outputs are complete; a leftover backup is harmless.
                let _ = fs::remove_file(&entry.backup);
            }
            Ok(())
        }
        Err(mut message) => {
            for (index, entry) in entries.iter().enumerate() {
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
                if index < staged && !entry.placed {
                    let _ = fs::remove_file(&entry.staged);
                }
            }
            if created {
                let _ = fs::remove_dir(dir);
            }
            Err(message)
        }
    }
}

/// Writes every content to its staging file, counting in `staged` the files
/// this call created.
fn stage(
    entries: &[Entry],
    input: &Path,
    files: &[(&str, String)],
    staged: &mut usize,
) -> Result<(), String> {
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
        *staged += 1;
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
