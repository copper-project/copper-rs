//! Host-side model and simulation asset downloads.

use serde::Deserialize;
use std::fs;
use std::io;
use std::path::{Path, PathBuf};

fn valid_size(size: u64, expected: Option<u64>) -> bool {
    size > 0 && expected.is_none_or(|expected| size == expected)
}

#[derive(Deserialize)]
struct LegacyEntry {
    resource: String,
    creation_time: f64,
}

// Older Copper releases stored each response beside a JSON .meta file.
// Use the adjacent file so caches also work after moving the project.
fn legacy_asset(root: &Path, url: &str, expected: Option<u64>) -> io::Result<Option<PathBuf>> {
    let entries = match fs::read_dir(root.join(".download-cache")) {
        Ok(entries) => entries,
        Err(err) if err.kind() == io::ErrorKind::NotFound => return Ok(None),
        Err(err) => return Err(err),
    };
    let mut newest = None;
    for entry in entries {
        let path = entry?.path();
        if path.extension().is_none_or(|ext| ext != "meta") {
            continue;
        }
        let Ok(meta) = serde_json::from_slice::<LegacyEntry>(&fs::read(&path)?) else {
            continue;
        };
        let asset = path.with_extension("");
        if meta.resource == url
            && newest
                .as_ref()
                .is_none_or(|(time, _)| meta.creation_time > *time)
            && fs::metadata(&asset).is_ok_and(|m| m.is_file() && valid_size(m.len(), expected))
        {
            newest = Some((meta.creation_time, asset));
        }
    }
    Ok(newest.map(|(_, path)| path))
}

/// Ensure a file is available at `destination`, optionally checking its exact size.
/// A valid cached file is reused without contacting the server.
pub fn ensure_asset(url: &str, destination: &Path, expected: Option<u64>) -> io::Result<()> {
    if fs::metadata(destination).is_ok_and(|m| m.is_file() && valid_size(m.len(), expected)) {
        return Ok(());
    }
    let root = destination
        .parent()
        .filter(|p| !p.as_os_str().is_empty())
        .unwrap_or(Path::new("."));
    fs::create_dir_all(root)?;
    let mut temporary = tempfile::NamedTempFile::new_in(root)?;
    let size = if let Some(path) = legacy_asset(root, url, expected)? {
        io::copy(&mut fs::File::open(path)?, temporary.as_file_mut())?
    } else {
        eprintln!("Downloading {url}");
        let mut response = ureq::get(url).call().map_err(io::Error::other)?;
        io::copy(
            &mut response.body_mut().as_reader(),
            temporary.as_file_mut(),
        )?
    };
    if !valid_size(size, expected) {
        return Err(io::Error::new(
            io::ErrorKind::InvalidData,
            format!("unexpected asset size for {url}: {size} bytes (expected {expected:?})"),
        ));
    }
    temporary.persist(destination)?;
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::io::{BufRead, BufReader, Write};
    use std::net::TcpListener;

    #[test]
    fn downloads_atomically_and_reuses_the_file_offline() {
        let server = TcpListener::bind("127.0.0.1:0").unwrap();
        let url = format!("http://{}/model", server.local_addr().unwrap());
        let worker = std::thread::spawn(move || {
            for _ in 0..2 {
                let (mut stream, _) = server.accept().unwrap();
                let mut reader = BufReader::new(&stream);
                let mut line = String::new();
                loop {
                    line.clear();
                    assert_ne!(reader.read_line(&mut line).unwrap(), 0);
                    if line == "\r\n" {
                        break;
                    }
                }
                stream
                    .write_all(
                        b"HTTP/1.1 200 OK\r\nContent-Length: 5\r\nConnection: close\r\n\r\nmodel",
                    )
                    .unwrap();
            }
        });
        let dir = tempfile::tempdir().unwrap();
        let path = dir.path().join("weights");
        fs::write(&path, b"old").unwrap();
        assert_eq!(
            ensure_asset(&url, &path, Some(8)).unwrap_err().kind(),
            io::ErrorKind::InvalidData
        );
        assert_eq!(fs::read(&path).unwrap(), b"old");
        ensure_asset(&url, &path, Some(5)).unwrap();
        worker.join().unwrap();
        ensure_asset(&url, &path, Some(5)).unwrap();
        assert_eq!(fs::read(path).unwrap(), b"model");
    }

    #[test]
    fn recovers_the_newest_matching_legacy_file_offline() {
        let dir = tempfile::tempdir().unwrap();
        let legacy = dir.path().join(".download-cache");
        fs::create_dir(&legacy).unwrap();
        for (name, url, time) in [
            ("old", "offline", 1),
            ("new", "offline", 2),
            ("other", "other-url", 3),
        ] {
            fs::write(legacy.join(name), name).unwrap();
            fs::write(
                legacy.join(format!("{name}.meta")),
                serde_json::json!({"resource":url,"creation_time":time}).to_string(),
            )
            .unwrap();
        }
        let destination = dir.path().join("asset");
        ensure_asset("offline", &destination, None).unwrap();
        assert_eq!(fs::read(destination).unwrap(), b"new");
    }
}
