//! LinuxPPS assert edges paired with a dedicated UBX-NAV-TIMEGPS stream.
//! All file and serial reads run in Copper's clock maintenance context.
use super::gps::{GPS_UNIX_SECONDS, WEEK_MS};
use super::protocol::{UbxFrame, extract_next_ubx_frame};
use cu_linux_resources::LinuxSerialPort;
use cu29::clock::sync::{ClockDomain, ClockObservation};
use cu29::clock_sync::{ClockReference, ClockReferenceBundle};
use cu29::prelude::*;
use cu29::resource::{BundleContext, ResourceBundle, ResourceManager};
use std::io::Read;
use std::time::{SystemTime, UNIX_EPOCH};

const SECOND: u64 = 1_000_000_000;

struct Label {
    gps_ns: u64,
    unix_ns: u64,
    error: u64,
}

fn timegps(frame: &UbxFrame) -> Option<Label> {
    let p = &frame.payload;
    if (frame.class_id, frame.msg_id, p.len()) != (1, 0x20, 16) || p[11] & 7 != 7 {
        return None;
    }
    let tow = u64::from(u32::from_le_bytes(p[..4].try_into().ok()?));
    let fractional = i32::from_le_bytes(p[4..8].try_into().ok()?);
    let week = u64::try_from(i16::from_le_bytes([p[8], p[9]])).ok()?;
    if tow >= WEEK_MS || fractional.unsigned_abs() > 500_000 || p[10] > 60 {
        return None;
    }
    // A TIMEGPS solution labels the second containing its navigation epoch.
    // The configured GPS-grid rising edge occurs at that second's start.
    let seconds = week * 604800 + tow / 1000;
    Some(Label {
        gps_ns: seconds.checked_mul(SECOND)?,
        unix_ns: (seconds + GPS_UNIX_SECONDS - u64::from(p[10])).checked_mul(SECOND)?,
        error: u64::from(u32::from_le_bytes(p[12..16].try_into().ok()?)),
    })
}

fn assert_edge(text: &str) -> Option<(u64, u32)> {
    let (stamp, seq) = text.trim().split_once('#')?;
    let (sec, nanos) = stamp.split_once('.')?;
    if nanos.len() != 9 {
        return None;
    }
    let ns = sec
        .parse::<u64>()
        .ok()?
        .checked_mul(SECOND)?
        .checked_add(nanos.parse().ok()?)?;
    Some((ns, seq.parse().ok()?))
}

pub struct LinuxPps {
    device: String,
    assert: String,
    baud: u32,
    error: u64,
    domain: ClockDomain,
    serial: Option<LinuxSerialPort>,
    buffer: Vec<u8>,
    last: Option<(u32, u64)>,
}

impl LinuxPps {
    fn pair(
        &mut self,
        label: Label,
        edge: (u64, u32),
        wall: u64,
        before: CuInstant,
        after: CuInstant,
    ) -> Option<ClockObservation> {
        let (stamp, seq) = edge;
        let age = wall.checked_sub(stamp)?;
        // Coarse UTC disambiguates seconds only. Never discipline to host UTC.
        if age >= SECOND || label.unix_ns.abs_diff(stamp) > SECOND / 4 || age > before.as_nanos() {
            return None;
        }
        if let Some((prev, time)) = self.last
            && (prev == seq || label.gps_ns <= time)
        {
            return None;
        }
        let span = (after - before).as_nanos();
        let raw = before.as_nanos() + span / 2 - age;
        // Include bracketing jitter and allow up to 1000 ppm relative slew
        // between CLOCK_REALTIME and the raw counter since the edge.
        let uncertainty = self
            .error
            .checked_add(label.error)?
            .checked_add(span)?
            .checked_add(age.div_ceil(1000))?;
        self.last = Some((seq, label.gps_ns));
        Some(ClockObservation {
            raw_local: CuInstant::from_nanos(raw),
            parent_ns: label.gps_ns,
            origin: ClockOrigin {
                source: ClockSource::Gnss,
                epoch: ClockEpoch::Gps,
            },
            uncertainty: CuDuration::from_nanos(uncertainty),
            domain: self.domain,
        })
    }
}

impl ClockReference for LinuxPps {
    fn create_clock(&self) -> CuResult<RobotClock> {
        Ok(RobotClock::new())
    }
    fn start(&mut self) -> CuResult<()> {
        self.buffer.clear();
        self.last = None;
        self.serial = Some(
            LinuxSerialPort::open(&self.device, self.baud, 1)
                .map_err(|e| CuError::new_with_cause("Opening GPS timing port", e))?,
        );
        Ok(())
    }
    fn domain(&self) -> ClockDomain {
        self.domain
    }
    fn poll(&mut self, clock: &RobotClock) -> CuResult<Option<ClockObservation>> {
        let serial = self
            .serial
            .as_mut()
            .ok_or(CuError::from("GPS timing port not started"))?;
        let mut bytes = [0; 512];
        let n = match serial.read(&mut bytes) {
            Ok(n) => n,
            Err(e)
                if matches!(
                    e.kind(),
                    std::io::ErrorKind::TimedOut | std::io::ErrorKind::WouldBlock
                ) =>
            {
                return Ok(None);
            }
            Err(e) => return Err(CuError::new_with_cause("Reading GPS timing port", e)),
        };
        if self.buffer.len() > 512 {
            self.buffer.clear();
        }
        self.buffer.extend_from_slice(&bytes[..n]);
        let mut latest = None;
        while let Some(frame) = extract_next_ubx_frame(&mut self.buffer) {
            if (frame.class_id, frame.msg_id) == (1, 0x20) {
                latest = timegps(&frame);
            }
        }
        let Some(label) = latest else { return Ok(None) };
        let text = std::fs::read_to_string(&self.assert)
            .map_err(|e| CuError::new_with_cause("Reading LinuxPPS assert", e))?;
        let edge = assert_edge(&text).ok_or(CuError::from("Invalid PPS assert timestamp"))?;
        let before = clock.raw_now();
        let wall = SystemTime::now()
            .duration_since(UNIX_EPOCH)
            .map_err(|_| CuError::from("Invalid system clock"))?;
        let after = clock.raw_now();
        Ok(self.pair(label, edge, wall.as_nanos() as u64, before, after))
    }
    fn stop(&mut self) -> CuResult<()> {
        self.serial = None;
        Ok(())
    }
}

pub struct LinuxPpsBundle;
cu29::bundle_resources!(LinuxPpsBundle: Reference = "reference");
impl ClockReferenceBundle for LinuxPpsBundle {
    type Reference = LinuxPps;
}
impl ResourceBundle for LinuxPpsBundle {
    fn build(
        bundle: BundleContext<Self>,
        config: Option<&ComponentConfig>,
        manager: &mut ResourceManager,
    ) -> CuResult<()> {
        let cfg = config.ok_or(CuError::from("GPS reference requires configuration"))?;
        let error = cfg
            .get::<u64>("capture_error_ns")?
            .filter(|e| *e > 0)
            .ok_or(CuError::from("Supply measured capture_error_ns"))?;
        let reference = LinuxPps {
            device: cfg
                .get::<String>("device")?
                .ok_or(CuError::from("Missing GPS timing device"))?,
            assert: cfg
                .get::<String>("assert")?
                .ok_or(CuError::from("Missing PPS assert path"))?,
            baud: cfg.get::<u32>("baud")?.unwrap_or(115200),
            error,
            domain: ClockDomain {
                id: cfg.get::<u8>("domain")?.unwrap_or(0),
                identity: *b"GPS-PPS0",
                session: cfg.get::<u64>("session")?.unwrap_or(0),
            },
            serial: None,
            buffer: Vec::new(),
            last: None,
        };
        manager.add_owned(bundle.key(LinuxPpsBundleId::Reference), reference)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{UbloxResourcesT, UbxSourceTask};
    use cu29::resource::Owned;
    struct Serial(Vec<u8>);
    impl embedded_io::ErrorType for Serial {
        type Error = core::convert::Infallible;
    }
    impl embedded_io::Read for Serial {
        fn read(&mut self, bytes: &mut [u8]) -> Result<usize, Self::Error> {
            let n = self.0.len();
            bytes[..n].copy_from_slice(&self.0);
            self.0.clear();
            Ok(n)
        }
    }
    impl embedded_io::Write for Serial {
        fn write(&mut self, buf: &[u8]) -> Result<usize, Self::Error> {
            Ok(buf.len())
        }
        fn flush(&mut self) -> Result<(), Self::Error> {
            Ok(())
        }
    }
    fn nav_stamps(clock: &RobotClock, tow: u32, gps: bool) -> [Tov; 3] {
        let mut p = [0; 92];
        p[..4].copy_from_slice(&tow.to_le_bytes());
        p[4..6].copy_from_slice(&2024u16.to_le_bytes());
        p[6..12].copy_from_slice(&[2, 3, 23, 59, 45, 7]);
        let wire = UbxFrame::from_message(1, 7, &p).to_wire_bytes();
        let mut task = UbxSourceTask::new(
            None,
            UbloxResourcesT {
                serial: Owned(Serial(wire)),
            },
        )
        .unwrap();
        assert!(!task.gps_tov);
        task.gps_tov = gps;
        let mut out = Default::default();
        task.process(&CuContext::from_clock(clock.clone()), &mut out)
            .unwrap();
        assert!(
            out.0.payload().is_some() && out.1.payload().is_some() && out.2.payload().is_some()
        );
        [out.0.tov, out.1.tov, out.2.tov]
    }
    use cu29::clock::sync::{ClockSync, SyncConfig, SyncState};

    fn frame(sec: u32) -> UbxFrame {
        let mut bytes = [0; 16];
        bytes[..4].copy_from_slice(&(sec * 1000).to_le_bytes());
        bytes[8..10].copy_from_slice(&2300u16.to_le_bytes());
        bytes[10] = 18;
        bytes[11] = 7;
        bytes[12] = 50;
        UbxFrame::from_message(1, 0x20, &bytes)
    }

    #[test]
    fn pulse_pairs_lock_and_stamp_delayed_navigation() {
        let mut provider = LinuxPps {
            device: String::new(),
            assert: String::new(),
            baud: 115200,
            error: 5000,
            domain: ClockDomain {
                id: 0,
                identity: *b"GPS-PPS0",
                session: 0,
            },
            serial: None,
            buffer: Vec::new(),
            last: None,
        };
        let (clock, mock) = RobotClock::mock();
        let mut sync = ClockSync::new(
            &clock,
            provider.domain(),
            SyncConfig::new(CuDuration::from_millis(1)),
        )
        .unwrap();
        for sec in 1..=3 {
            let mut bytes = frame(sec).to_wire_bytes();
            let label = timegps(&extract_next_ubx_frame(&mut bytes).unwrap()).unwrap();
            let wall = label.unix_ns + 123_000_000;
            let edge =
                assert_edge(&format!("{}.000000000#{sec}\n", label.unix_ns / SECOND)).unwrap();
            mock.set_value(u64::from(sec) * SECOND + 123_000_000);
            let raw = clock.raw_now();
            let sample = provider.pair(label, edge, wall, raw, raw).unwrap();
            assert_eq!(sample.raw_local.as_nanos(), u64::from(sec) * SECOND);
            assert!(
                provider
                    .pair(timegps(&frame(sec)).unwrap(), edge, wall, raw, raw)
                    .is_none()
            );
            assert!(
                provider
                    .pair(timegps(&frame(sec + 1)).unwrap(), edge, wall, raw, raw)
                    .is_none()
            );
            sync.observe(sample).unwrap();
            sync.update().unwrap();
        }
        assert_eq!(sync.status().state, SyncState::Locked);
        let stamp = clock.now() - CuDuration::from_millis(23);
        assert_eq!(nav_stamps(&clock, 3100, true), [Tov::Time(stamp); 3]);
        assert_eq!(nav_stamps(&clock, 3100, false), [Tov::Time(clock.now()); 3]);
        sync.reference_lost();
        assert_eq!(sync.update().unwrap().state, SyncState::Holdover);
        assert_eq!(nav_stamps(&clock, 3100, true), [Tov::Time(stamp); 3]);
        mock.increment(CuDuration::from_secs(6));
        assert_eq!(nav_stamps(&clock, 9100, true), [Tov::None; 3]);
    }

    #[test]
    fn require_valid_gps_week_tow_and_leap_seconds() {
        for flags in [3, 5, 6] {
            let mut f = frame(1);
            f.payload[11] = flags;
            assert!(timegps(&f).is_none());
        }
        assert!(timegps(&frame(604800)).is_none());
        assert!(assert_edge("1.2#3").is_none());
    }
}
