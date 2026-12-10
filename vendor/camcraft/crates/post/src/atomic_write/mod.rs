//! Crash-safe file writer for post.exe's program, log and trace files (#5891).
//! Provenance: the general write-temp, sync, rename-over pattern (POSIX
//! `rename(2)` atomicity; Windows `MoveFileExW` replace); this Rust is ours.
//!
//! A write goes to a sibling temp file, is flushed and synced, and only
//! then renamed over the destination. A failure at any step deletes the
//! temp file this run created and leaves the old destination byte for byte.
//! Refused by name: a read-only destination, anything that is not a regular
//! file (directory, FIFO, device), a hard-linked file (unix), a file of
//! another user that this user cannot write (unix), a dangling symlink. A
//! symlink's target is replaced (the link stays); the file mode is kept on unix.

use std::fs;
use std::io::{self, Write};
use std::path::{Path, PathBuf};
use std::sync::atomic::{AtomicU64, Ordering};

static COUNTER: AtomicU64 = AtomicU64::new(0);
const TEMP_TRIES: usize = 16;

/// Write `bytes` to `dest` atomically. The error text names the path.
pub fn write_atomic(dest: &Path, bytes: &[u8]) -> Result<(), String> {
    write_atomic_with(dest, |file| file.write_all(bytes))
}

/// As [`write_atomic`], with the fill step as a seam: a test makes it fail
/// part-way and checks that the destination is untouched.
pub fn write_atomic_with(
    dest: &Path,
    fill: impl FnOnce(&mut fs::File) -> io::Result<()>,
) -> Result<(), String> {
    let name = dest.display();
    let target = resolve_target(dest)?;
    let old = match fs::metadata(&target) {
        Ok(meta) => {
            check_replaceable(&name.to_string(), &meta)?;
            Some(meta)
        }
        Err(e) if e.kind() == io::ErrorKind::NotFound => None,
        Err(e) => return Err(format!("cannot inspect {name}: {e}")),
    };
    let dir = match target.parent() {
        Some(p) if !p.as_os_str().is_empty() => p.to_path_buf(),
        _ => PathBuf::from("."),
    };
    let (mut file, temp) = create_temp(&dir).map_err(|e| format!("cannot write {name}: {e}"))?;
    let result = stage(&mut file, &target, old.as_ref(), fill);
    drop(file);
    let result = result.and_then(|()| fs::rename(&temp, &target));
    result.map_err(|e| {
        let _ = fs::remove_file(&temp); // only a temp file that this run created
        let kept = if old.is_some() { "; the old file is kept" } else { "" };
        format!("cannot write {name}: {e}{kept}")
    })
}

/// A regular, writable, single-name file may be replaced; anything else is
/// refused by name rather than silently turned into a different file.
fn check_replaceable(name: &str, meta: &fs::Metadata) -> Result<(), String> {
    if !meta.is_file() {
        return Err(format!("{name} is not a regular file; refusing to replace it"));
    }
    if meta.permissions().readonly() {
        return Err(format!("{name} is read-only; refusing to replace it"));
    }
    #[cfg(unix)]
    {
        use std::os::unix::fs::MetadataExt;
        if meta.nlink() > 1 {
            return Err(format!(
                "{name} has {} hard links; replacing it would cut the other names loose",
                meta.nlink()
            ));
        }
    }
    Ok(())
}

/// Create a fresh temp file beside the target. A name that exists is not
/// ours: it is left alone and the next name is tried.
fn create_temp(dir: &Path) -> io::Result<(fs::File, PathBuf)> {
    for _ in 0..TEMP_TRIES {
        let n = COUNTER.fetch_add(1, Ordering::Relaxed);
        let temp = dir.join(format!(".post-write-{}-{n}.tmp", std::process::id()));
        match fs::OpenOptions::new().write(true).create_new(true).open(&temp) {
            Ok(file) => return Ok((file, temp)),
            Err(e) if e.kind() == io::ErrorKind::AlreadyExists => continue,
            Err(e) => return Err(e),
        }
    }
    Err(io::Error::other("no free temp file name"))
}

fn stage(
    file: &mut fs::File,
    target: &Path,
    old: Option<&fs::Metadata>,
    fill: impl FnOnce(&mut fs::File) -> io::Result<()>,
) -> io::Result<()> {
    #[cfg(unix)]
    if let Some(old) = old {
        refuse_foreign_file(file, target, old)?;
    }
    fill(file)?;
    file.flush()?;
    file.sync_all()?;
    #[cfg(unix)]
    if let Some(old) = old {
        file.set_permissions(old.permissions())?;
    }
    #[cfg(not(unix))]
    let _ = (target, old);
    Ok(())
}

/// A file of another user that this user cannot write would change owner
/// when replaced. The new temp file shows our own uid: no libc call needed.
#[cfg(unix)]
fn refuse_foreign_file(file: &fs::File, target: &Path, old: &fs::Metadata) -> io::Result<()> {
    use std::os::unix::fs::MetadataExt;
    if file.metadata()?.uid() != old.uid() && fs::OpenOptions::new().write(true).open(target).is_err() {
        return Err(io::Error::new(
            io::ErrorKind::PermissionDenied,
            "the file belongs to another user and is not writable by this one",
        ));
    }
    Ok(())
}

/// A symlink is followed to its target, so the link survives; a link that
/// points nowhere is refused by name.
fn resolve_target(dest: &Path) -> Result<PathBuf, String> {
    let name = dest.display();
    match fs::symlink_metadata(dest) {
        Ok(meta) if meta.file_type().is_symlink() => fs::canonicalize(dest)
            .map_err(|e| format!("{name} is a symlink with no usable target: {e}")),
        Ok(_) => Ok(dest.to_path_buf()),
        Err(e) if e.kind() == io::ErrorKind::NotFound => Ok(dest.to_path_buf()),
        Err(e) => Err(format!("cannot inspect {name}: {e}")),
    }
}

#[cfg(test)]
mod tests;
