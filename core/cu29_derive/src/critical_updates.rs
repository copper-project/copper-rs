use std::collections::hash_map::DefaultHasher;
use std::fs::{self, File};
use std::hash::{Hash, Hasher};
use std::io::{self, Write};
use std::path::Path;
use std::time::Duration;

const VERSION: &str = env!("CARGO_PKG_VERSION");
const DAY: Duration = Duration::from_secs(24 * 60 * 60);

pub(super) fn check(project: &Path) {
    let Some(cache) = dirs::cache_dir() else {
        return;
    };
    let cache = cache.join("copper/critical-updates").join(VERSION);
    let offline = std::env::var("CARGO_NET_OFFLINE").as_deref() == Ok("true");
    if let Ok(Some(notice)) = cached_notice(&cache, project, !offline, fetch) {
        let _ = writeln!(
            io::stderr().lock(),
            "Copper {VERSION} critical update: {notice}\n\
             To disable these checks, enable the `disable-critical-update-checks` feature on your `cu29` dependency."
        );
    }
}

// A 404 withdraws a notice. Other failures preserve the last successful response.
fn fetch() -> io::Result<String> {
    let agent: ureq::Agent = ureq::Agent::config_builder()
        .timeout_global(Some(Duration::from_secs(2)))
        .max_redirects(0)
        .build()
        .into();
    let url = format!("https://cdn.copper-robotics.com/critical-updates/{VERSION}");
    match agent.get(url).call() {
        Ok(mut response) if response.status() == 200 => {
            let bytes = response
                .body_mut()
                .with_config()
                .limit(4096)
                .read_to_vec()
                .map_err(io::Error::other)?;
            let text = std::str::from_utf8(&bytes).map_err(io::Error::other)?;
            if text.trim().is_empty()
                || text
                    .chars()
                    .any(|c| c.is_control() && !matches!(c, '\r' | '\n' | '\t'))
            {
                return Err(io::Error::other("invalid notice"));
            }
            Ok(text.split_whitespace().collect::<Vec<_>>().join(" "))
        }
        Err(ureq::Error::StatusCode(404)) => Ok(String::new()),
        _ => Err(io::Error::other("notice unavailable")),
    }
}

fn fresh(file: &File) -> io::Result<bool> {
    let meta = file.metadata()?;
    Ok(meta.len() > 0 && meta.modified()?.elapsed().is_ok_and(|age| age < DAY))
}

fn cached_notice(
    cache: &Path,
    project: &Path,
    online: bool,
    fetch: impl FnOnce() -> io::Result<String>,
) -> io::Result<Option<String>> {
    fs::create_dir_all(cache)?;
    let mut attempt = File::options()
        .create(true)
        .truncate(false)
        .read(true)
        .write(true)
        .open(cache.join("attempt"))?;
    // Another compiler is refreshing or displaying the notice. Let it finish.
    if attempt.try_lock().is_err() {
        return Ok(None);
    }
    let notice_path = cache.join("notice");
    if online && !fresh(&attempt)? {
        attempt.write_all(b"1")?;
        if let Ok(notice) = fetch() {
            let mut tmp = tempfile::NamedTempFile::new_in(cache)?;
            tmp.write_all(notice.as_bytes())?;
            tmp.persist(&notice_path)?;
        }
    }
    let notice = match fs::read_to_string(notice_path) {
        Ok(text) if !text.is_empty() => text,
        _ => return Ok(None),
    };
    let mut key = DefaultHasher::new();
    (project, &notice).hash(&mut key);
    let mut shown = File::options()
        .create(true)
        .truncate(false)
        .read(true)
        .write(true)
        .open(cache.join(format!("shown-{:016x}", key.finish())))?;
    if fresh(&shown)? {
        return Ok(None);
    }
    shown.write_all(b"1")?;
    Ok(Some(notice))
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::time::SystemTime;

    #[test]
    fn caches_refreshes_failures_and_displays_per_project() {
        let dir = tempfile::tempdir().unwrap();
        let cache = dir.path();
        let project = Path::new("app");
        let expire = || {
            File::options()
                .write(true)
                .open(cache.join("attempt"))
                .unwrap()
                .set_modified(SystemTime::now() - DAY)
                .unwrap()
        };
        let check = |project, online, fetch: fn() -> io::Result<String>| {
            cached_notice(cache, project, online, fetch).unwrap()
        };
        let unexpected = || panic!("unexpected network request");
        assert_eq!(check(project, false, unexpected), None);
        assert_eq!(
            check(project, true, || Ok("upgrade".into())).as_deref(),
            Some("upgrade")
        );
        assert_eq!(check(project, true, unexpected), None);
        expire();
        assert_eq!(
            check(Path::new("other"), true, || Err(io::Error::other(
                "timeout"
            )))
            .as_deref(),
            Some("upgrade")
        );
        assert_eq!(check(project, true, unexpected), None);
        expire();
        assert_eq!(check(project, true, || Ok(String::new())), None);
        assert_eq!(check(Path::new("third"), true, unexpected), None);
    }
}
