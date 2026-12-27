//! Resolve millisecond NAV-PVT epochs on a GPS-disciplined execution clock.
use cu_gnss_payloads::GnssEpochTime;
use cu29::clock::{ClockEpoch, CuTime, RobotClock, sync::SyncState};

pub(crate) const WEEK_MS: u64 = 604_800_000;
pub(crate) const GPS_UNIX_SECONDS: u64 = 315_964_800;

pub(crate) fn measurement_time(clock: &RobotClock, epoch: &GnssEpochTime) -> Option<CuTime> {
    if clock.origin().epoch != ClockEpoch::Gps
        || !matches!(
            clock.sync_status()?.state,
            SyncState::Locked | SyncState::Holdover
        )
    {
        return None;
    }
    resolve(clock.now(), epoch)
}

fn resolve(now: CuTime, epoch: &GnssEpochTime) -> Option<CuTime> {
    let tow = u64::from(epoch.itow_ms);
    if !(epoch.valid_date && epoch.valid_time && epoch.fully_resolved) || tow >= WEEK_MS {
        return None;
    }
    let mut ms = now.as_millis() / WEEK_MS * WEEK_MS + tow;
    if ms > now.as_millis() {
        ms = ms.checked_sub(WEEK_MS)?;
    }
    if now.as_millis() - ms > 1000 {
        return None;
    }
    // Check the receiver calendar independently. Week-old queued messages can
    // have the same iTOW. UTC is only a sanity check, never the time source.
    let year = u64::from(epoch.year);
    let month = u64::from(epoch.month);
    let day = u64::from(epoch.day);
    if year < 1980
        || !(1..=12).contains(&month)
        || !(1..=31).contains(&day)
        || epoch.hour >= 24
        || epoch.minute >= 60
        || epoch.second > 60
    {
        return None;
    }
    // Gregorian date, with March as month zero to put leap day at year end.
    let y = year - u64::from(month <= 2);
    let m = (month + 9) % 12;
    let days = 365 * y + y / 4 - y / 100 + y / 400 + (153 * m + 2) / 5 + day - 1 - 719468;
    let utc = days * 86400
        + u64::from(epoch.hour) * 3600
        + u64::from(epoch.minute) * 60
        + u64::from(epoch.second);
    if (ms / 1000 + GPS_UNIX_SECONDS).abs_diff(utc) > 60 {
        return None;
    }
    Some(CuTime::from_millis(ms))
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn rollover_rejects_future_old_and_unresolved_epochs() {
        // GPS week 2300 begins at 2024-02-03 23:59:42 UTC.
        let now = CuTime::from_millis(2300 * WEEK_MS + 25);
        let mut epoch = GnssEpochTime {
            year: 2024,
            month: 2,
            day: 3,
            hour: 23,
            minute: 59,
            second: 41,
            itow_ms: 604_799_950,
            valid_date: true,
            valid_time: true,
            fully_resolved: true,
            ..Default::default()
        };
        assert_eq!(
            resolve(now, &epoch).unwrap().as_millis(),
            now.as_millis() - 75
        );
        epoch.itow_ms = 30;
        assert_eq!(resolve(now, &epoch), None);
        epoch.itow_ms = 604_798_000;
        assert_eq!(resolve(now, &epoch), None);
        epoch.itow_ms = 0;
        epoch.fully_resolved = false;
        assert_eq!(resolve(now, &epoch), None);
        epoch.fully_resolved = true;
        epoch.day += 7;
        assert_eq!(resolve(now, &epoch), None);
    }
}
