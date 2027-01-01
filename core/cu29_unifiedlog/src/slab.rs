//! File naming and publication shared by the disk log backends.
use std::io;
use std::path::{Path, PathBuf};

/// Resolve a numbered slab from a unified log base path.
pub fn slab_path(path: &Path, index: usize) -> io::Result<PathBuf> {
    let stem = path
        .file_stem()
        .and_then(|s| s.to_str())
        .ok_or_else(|| io::Error::other("Invalid log file name"))?;
    let extension = path
        .extension()
        .and_then(|s| s.to_str())
        .ok_or_else(|| io::Error::other("Log file requires an extension"))?;
    Ok(path.with_file_name(format!("{stem}_{index}.{extension}")))
}

pub(crate) fn publish_slab_family(path: &Path) -> io::Result<()> {
    // Remove old suffixes only for this explicitly replaced log.
    for index in 1.. {
        match std::fs::remove_file(slab_path(path, index)?) {
            Ok(()) => {}
            Err(e) if e.kind() == io::ErrorKind::NotFound => break,
            Err(e) => return Err(e),
        }
    }
    match std::fs::remove_file(path) {
        Ok(()) => {}
        Err(e) if e.kind() == io::ErrorKind::NotFound => {}
        Err(e) => return Err(e),
    }
    let target = slab_path(path, 0)?;
    #[cfg(unix)]
    std::os::unix::fs::symlink(target.file_name().unwrap(), path)?;
    #[cfg(not(unix))]
    std::fs::hard_link(target, path)?;
    Ok(())
}
