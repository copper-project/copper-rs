//! Drone position exchange, flight telemetry and operator requests.
use crate::link::Ground;
use crate::{COUNT, Cue, assignment::millimetres, radio};
use cu29::bincode;
use cu29::prelude::*;
use cu29::units::si::{f32::Length, length::meter};
#[cfg(not(target_arch = "wasm32"))]
use zenoh::{Config, Wait};

pub const RETRY: u64 = 8;

#[derive(
    Default,
    Debug,
    cu29::prelude::Reflect,
    serde::Serialize,
    serde::Deserialize,
    Clone,
    Copy,
    bincode::Encode,
    bincode::Decode,
)]
#[bincode(crate = "cu29::bincode")]
pub struct Position {
    pub epoch: u64,
    pub xyz: [i32; 3],
    pub attempt: u64,
}

/// Freeze one local navigation observation per command. Duplicate commands
/// neither resample the sensors nor reset the retry cadence.
#[derive(Default, Reflect, bincode::Encode, bincode::Decode)]
#[bincode(crate = "cu29::bincode")]
pub struct PositionBroadcast {
    command: Command,
    sample: Option<Position>,
    sampled_at: Tov,
    wait: u64,
}

impl Freezable for PositionBroadcast {
    fn freeze<E: bincode::enc::Encoder>(
        &self,
        encoder: &mut E,
    ) -> Result<(), bincode::error::EncodeError> {
        bincode::Encode::encode(self, encoder)
    }
    fn thaw<D: bincode::de::Decoder>(
        &mut self,
        decoder: &mut D,
    ) -> Result<(), bincode::error::DecodeError> {
        *self = bincode::Decode::decode(decoder)?;
        Ok(())
    }
}

impl CuTask for PositionBroadcast {
    type Resources<'r> = ();
    type Input<'m> = input_msg!('m, Command, crate::flight::ActiveTrack, cu_sensor_payloads::BarometerPayload, cu_gnss_payloads::GnssFixSolution);
    type Output<'m> = output_msg!(Position);
    fn new(_: Option<&ComponentConfig>, _: ()) -> CuResult<Self> {
        Ok(Self::default())
    }

    fn process(
        &mut self,
        _ctx: &CuContext,
        (command, active_track, barometer, gnss): &Self::Input<'_>,
        out: &mut Self::Output<'_>,
    ) -> CuResult<()> {
        out.clear_payload();
        if let Some(&cmd) = command.payload()
            && cmd.epoch > self.command.epoch
        {
            self.command = cmd;
            self.sample = None;
            self.wait = 0;
        }
        let Some(Some(track)) = active_track.payload() else {
            return Ok(());
        };
        if self.command.epoch <= track.epoch {
            self.sample = None;
            return Ok(());
        }
        if self.wait > 0 {
            self.wait -= 1;
            return Ok(());
        }
        if let Some(sample) = self.sample.as_mut() {
            sample.attempt += 1;
        } else {
            let (Some(&baro), Some(&fix)) = (
                barometer.payload(),
                gnss.payload().filter(|f| f.gnss_fix_ok),
            ) else {
                return Ok(());
            };
            let xyz = crate::flight::navigation(fix, baro).position;
            if ![xyz.x, xyz.y, xyz.z].iter().all(|v| v.value.is_finite()) {
                return Ok(());
            }
            self.sample = Some(Position {
                epoch: self.command.epoch,
                xyz: millimetres(xyz),
                attempt: 0,
            });
            self.sampled_at = gnss.tov;
        }
        self.wait = RETRY - 1;
        out.set_payload(self.sample.unwrap());
        out.tov = self.sampled_at;
        Ok(())
    }
}

// Key randomness by packet so scheduling and receive order don't change the link.
pub fn delay(seed: u64, epoch: u64, attempt: u64, sender: usize, receiver: usize) -> Option<u64> {
    let mut x =
        seed ^ epoch.rotate_left(32) ^ (attempt << 16) ^ ((sender as u64) << 8) ^ receiver as u64;
    x = (x ^ (x >> 30)).wrapping_mul(0xbf58476d1ce4e5b9);
    x = (x ^ (x >> 27)).wrapping_mul(0x94d049bb133111eb);
    x ^= x >> 31;
    (x % 100 >= 10).then_some(1 + (x >> 32) % 12)
}

#[derive(
    Default,
    Debug,
    cu29::prelude::Reflect,
    serde::Serialize,
    serde::Deserialize,
    Clone,
    Copy,
    bincode::Encode,
    bincode::Decode,
)]
#[bincode(crate = "cu29::bincode")]
pub struct Report {
    tick: u64,
    rgb: [u8; 3],
    armed: bool,
    leadership: crate::consensus::Leadership,
    epoch: u64,
    cue: Cue,
    settled: bool,
    changed: bool,
}

pub fn flight_tick(ctx: &CuContext) -> u64 {
    flight_tick_at(ctx.now())
}

fn flight_tick_at(time: CuTime) -> u64 {
    (time.as_nanos() * u64::from(crate::flight::HZ)).div_ceil(1_000_000_000)
}

pub fn report_due(tick: u64, id: usize) -> bool {
    let period = u64::from(crate::flight::HZ / 10);
    tick > 0 && (tick - 1) % period == id as u64 % period
}

#[derive(Reflect, bincode::Encode, bincode::Decode)]
#[bincode(crate = "cu29::bincode")]
pub struct Telemetry {
    track: crate::flight::ActiveTrack,
    settled: u32,
    changed: bool,
}
impl Freezable for Telemetry {
    fn freeze<E: bincode::enc::Encoder>(
        &self,
        encoder: &mut E,
    ) -> Result<(), bincode::error::EncodeError> {
        bincode::Encode::encode(self, encoder)
    }
    fn thaw<D: bincode::de::Decoder>(
        &mut self,
        decoder: &mut D,
    ) -> Result<(), bincode::error::DecodeError> {
        *self = bincode::Decode::decode(decoder)?;
        Ok(())
    }
}
impl CuTask for Telemetry {
    type Resources<'r> = ();
    type Input<'m> = input_msg!('m, crate::flight::Light, bool, crate::flight::ActiveTrack,crate::consensus::Leadership,cu_sensor_payloads::BarometerPayload,cu_gnss_payloads::GnssFixSolution);
    type Output<'m> = output_msg!(Report);
    fn new(_: Option<&ComponentConfig>, _: ()) -> CuResult<Self> {
        Ok(Self {
            track: None,
            settled: 0,
            changed: false,
        })
    }
    fn process(
        &mut self,
        ctx: &CuContext,
        (lamp, arming, active_track, leadership, barometer, gnss): &Self::Input<'_>,
        out: &mut Self::Output<'_>,
    ) -> CuResult<()> {
        let id = ctx.instance_id() as usize;
        let tick = flight_tick(ctx);
        let track = active_track.payload().copied().flatten();
        if let Some(t) = track {
            if let Some(old) = self.track
                && old.epoch != t.epoch
            {
                self.changed = old.slot != t.slot;
                self.settled = 0;
            }
            let close = t.armed()
                && barometer
                    .payload()
                    .zip(gnss.payload())
                    .is_some_and(|(&baro, &fix)| {
                        let position = crate::flight::navigation(fix, baro).position;
                        fix.gnss_fix_ok
                            && position.distance(t.cue.sample(t.slot, t.tick, t.count))
                                <= Length::new::<meter>(0.25)
                    });
            self.settled = if close {
                self.settled.saturating_add(1)
            } else {
                0
            };
            self.track = track;
        }
        if report_due(tick, id)
            && let Some(light) = lamp.payload()
        {
            out.set_payload(Report {
                tick,
                rgb: light.srgb(),
                armed: arming.payload().copied().unwrap_or(false),
                leadership: leadership.payload().copied().unwrap_or_default(),
                cue: track.map(|t| t.cue).unwrap_or_default(),
                epoch: track.map_or(0, |t| t.epoch),
                changed: self.changed,
                settled: self.settled >= crate::flight::HZ / 2,
            });
            out.tov = Tov::Time(ctx.now());
        } else {
            out.clear_payload();
        }
        Ok(())
    }
}

/// Ground station display state. Index reports by Copper origin.
pub struct Display {
    seed: u64,
    status: radio::Status,
    latest: Vec<Report>,
    reports: Vec<(u64, usize, Report)>,
    last_report: [u64; COUNT],
    tick: u64,
}

impl Display {
    pub fn new(seed: u64) -> Self {
        Self {
            seed,
            status: radio::Status::default(),
            latest: vec![Report::default(); COUNT],
            reports: Vec::with_capacity(COUNT * 2),
            last_report: [0; COUNT],
            tick: 0,
        }
    }

    pub fn status(&self) -> &radio::Status {
        &self.status
    }

    pub fn update(
        &mut self,
        time: CuTime,
        reports: &CuMsg<crate::link::Reports>,
        membership: &CuMsg<crate::link::Membership>,
    ) {
        let now = flight_tick_at(time);
        if let Some(view) = membership.payload() {
            // Ground waits for the initial full view before accepting requests.
            // A departure is permanent for this show, even if old reports arrive.
            for id in 0..COUNT {
                if !view.contains(id as u32) {
                    self.status.lights.disabled[id / 8] |= 1 << (id % 8);
                }
            }
        }
        for msg in reports.payload().into_iter().flat_map(|batch| &batch.0) {
            if let Some((id, &report)) = crate::link::drone_sample(crate::sim::drone_code(), msg)
                && let Some(ticks) = delay(self.seed, report.tick, 0, id, COUNT)
            {
                self.reports.push((now + ticks, id, report));
            }
        }
        // All simulated deliveries take at least one tick. Age the inbox once
        // per clock advance, including ticks with no incoming reports.
        if self.tick == now {
            return;
        }
        self.tick = now;
        // Six missed reports at 10 Hz. Never infer disarming from silence.
        let timeout = u64::from(crate::flight::HZ) * 6 / 10;
        for (id, &last) in self.last_report.iter().enumerate() {
            if last == 0 || now.saturating_sub(last) >= timeout {
                self.status.lights.stale[id / 8] |= 1 << (id % 8);
            }
        }
        self.reports.retain(|&(due, id, report)| {
            if due > now {
                return true;
            }
            if radio::contains(&self.status.lights.disabled, id) {
                return false;
            }
            if report.tick > self.last_report[id] {
                self.last_report[id] = report.tick;
                self.latest[id] = report;
                let role = report.leadership;
                if role.term > self.status.term {
                    self.status.term = role.term;
                    self.status.leader = None;
                }
                if self.status.leader == Some(id as u8) && role.leader != self.status.leader {
                    self.status.leader = None;
                }
                if role.term == self.status.term && role.leader == Some(id as u8) {
                    self.status.leader = role.leader;
                    self.status.matching = role.matching;
                    self.status.conflict = role.conflict;
                }
                if report.epoch > self.status.epoch {
                    self.status.epoch = report.epoch;
                    self.status.cue = if report.cue == Cue::Parked && self.status.cue != Cue::Parked
                    {
                        Cue::Landing
                    } else {
                        report.cue
                    };
                }
                self.status.lights.rgb[id] = report.rgb;
                let bit = 1 << (id % 8);
                if now.saturating_sub(report.tick) < timeout {
                    self.status.lights.stale[id / 8] &= !bit;
                }
                let armed = &mut self.status.lights.armed[id / 8];
                if report.armed {
                    *armed |= bit;
                } else {
                    *armed &= !bit;
                }
            }
            false
        });
        let s = &mut self.status;
        if s.leader.is_some_and(|id| {
            radio::contains(&s.lights.disabled, id as usize)
                || radio::contains(&s.lights.stale, id as usize)
        }) {
            s.leader = None;
        }
        let live = self
            .latest
            .iter()
            .enumerate()
            .filter(|(id, _)| !radio::contains(&s.lights.disabled, *id));
        s.changed = live
            .clone()
            .filter(|(_, r)| r.epoch == s.epoch && r.changed)
            .count() as u8;
        s.healed = s.leader.is_some()
            && live.clone().all(|(id, r)| {
                r.epoch == s.epoch && r.settled && !radio::contains(&s.lights.stale, id)
            });
        if s.cue == Cue::Landing
            && live
                .clone()
                .all(|(_, r)| r.epoch == s.epoch && r.cue == Cue::Parked)
        {
            s.cue = Cue::Parked
        }
    }
}

#[derive(
    Default,
    PartialEq,
    Debug,
    Clone,
    Copy,
    Reflect,
    serde::Serialize,
    serde::Deserialize,
    bincode::Encode,
    bincode::Decode,
)]
#[bincode(crate = "cu29::bincode")]
pub struct Command {
    pub epoch: u64,
    pub restart: Option<Cue>,
    pub start_tick: u64,
}

pub struct Network {
    ground: Option<Ground>,
}

#[cfg(not(target_arch = "wasm32"))]
pub(crate) fn config() -> zenoh::Result<Config> {
    let mut cfg = Config::default();
    cfg.insert_json5("scouting/multicast/enabled", "false")?;
    cfg.insert_json5("listen/endpoints", r#"["tcp/127.0.0.1:0"]"#)?;
    Ok(cfg)
}

impl Network {
    #[cfg(test)]
    pub fn open(seed: u64) -> zenoh::Result<(crate::Fleet, Self)> {
        Self::preview(seed, None)
    }

    #[cfg(target_arch = "wasm32")]
    pub fn browser(seed: u64) -> CuResult<(crate::Fleet, Self)> {
        let (clock, mock) = RobotClock::mock();
        let fleet = crate::Fleet::new(clock.clone(), mock, seed, None)?;
        let ground = Some(Ground::new(clock, seed, None)?);
        Ok((fleet, Self { ground }))
    }
    #[cfg(not(target_arch = "wasm32"))]
    pub fn preview(
        seed: u64,
        recording: Option<&std::path::Path>,
    ) -> zenoh::Result<(crate::Fleet, Self)> {
        // Keep peer fan-out on the drone session. Only ground traffic crosses
        // TCP, so bursts of peer samples cannot starve the control channel.
        let drones = zenoh::open(config()?).wait()?;
        Self::with_station(seed, &drones, recording, |clock| {
            let mut cfg = config()?;
            let address = drones
                .info()
                .locators()
                .wait()
                .into_iter()
                .next()
                .ok_or("No drone endpoint")?;
            cfg.insert_json5("connect/endpoints", &format!(r#"["{address}"]"#))?;
            let station = zenoh::open(cfg).wait()?;
            Ok(Ground::new(clock, &station, seed, recording)?)
        })
    }

    #[cfg(test)]
    pub fn local(seed: u64) -> zenoh::Result<(crate::Fleet, Self)> {
        let session = zenoh::open(config()?).wait()?;
        Self::with_station(seed, &session, None, |clock| {
            Ok(Ground::new(clock, &session, seed, None)?)
        })
    }

    #[cfg(not(target_arch = "wasm32"))]
    fn with_station(
        seed: u64,
        drones: &zenoh::Session,
        recording: Option<&std::path::Path>,
        connect: impl FnOnce(RobotClock) -> zenoh::Result<Ground>,
    ) -> zenoh::Result<(crate::Fleet, Self)> {
        let (clock, mock) = RobotClock::mock();
        let fleet = crate::Fleet::new(clock.clone(), mock, drones, seed, recording)?;
        let ground = if recording.is_some() {
            Some(connect(clock)?)
        } else {
            connect(clock)
                .inspect_err(|err| eprintln!("Ground station unavailable. {err}"))
                .ok()
        };
        Ok((fleet, Self { ground }))
    }

    pub fn receive_status(&mut self) -> Option<&radio::Status> {
        self.ground
            .as_mut()?
            .poll()
            .inspect_err(|err| eprintln!("Telemetry failed. {err}"))
            .ok()
    }

    pub fn request(&mut self, cue: Option<(Cue, u64)>) {
        if let (Some(ground), Some((cue, epoch))) = (&mut self.ground, cue)
            && let Err(err) = ground.broadcast(Command {
                epoch,
                restart: Some(cue),
                start_tick: 0,
            })
        {
            eprintln!("Cue delivery failed. {err}");
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn console_checks_origin_and_releases_due_reports_on_quiet_ticks() {
        let mut console = Display::new(0);
        let tick = (1..100)
            .find(|&t| delay(0, t, 0, 3, COUNT).is_some())
            .unwrap();
        let mut msg = CuMsg::new(Some(Report {
            tick,
            rgb: [1, 2, 3],
            armed: false,
            leadership: Default::default(),
            ..Default::default()
        }));
        let origin = |instance_id| CuMsgOrigin {
            subsystem_code: crate::sim::drone_code(),
            instance_id,
            cl_id: 0,
        };
        let mut batch = crate::link::Reports::default();
        msg.metadata.set_origin(origin(COUNT as u32));
        batch.0.push(msg.clone());
        msg.metadata.set_origin(origin(3));
        batch.0.push(msg);
        console.update(
            CuTime::default(),
            &CuMsg::new(Some(batch)),
            &CuMsg::default(),
        );
        assert_eq!(console.reports.len(), 1);
        assert_eq!(console.status.lights.rgb[3], [0; 3]);
        console.update(
            CuTime::from_nanos(200_000_000),
            &CuMsg::default(),
            &CuMsg::default(),
        );
        assert_eq!(console.status.lights.rgb[3], [1, 2, 3]);
        assert_eq!(console.status.lights.disabled[0], 0);
        assert!(!radio::contains(&console.status.lights.stale, 3));
        console.update(
            CuTime::from_nanos(1_000_000_000),
            &CuMsg::default(),
            &CuMsg::default(),
        );
        assert!(radio::contains(&console.status.lights.stale, 3));
    }

    #[test]
    fn departure_without_a_final_report_supersedes_queued_telemetry() {
        let mut console = Display::new(0);
        let mut view = crate::link::Membership::default();
        for id in 0..COUNT {
            view.set(id as u32, id != 3);
        }
        console.status.leader = Some(3);
        console.reports.push((
            1,
            3,
            Report {
                tick: 1,
                epoch: 42,
                ..Report::default()
            },
        ));
        console.update(
            CuTime::from_nanos(200_000_000),
            &CuMsg::default(),
            &CuMsg::new(Some(view)),
        );
        assert_eq!(console.status.leader, None);
        assert_eq!(console.status.epoch, 0);
        assert_eq!(console.status.lights.disabled[0], 1 << 3);
        assert!(console.reports.is_empty());
    }

    #[test]
    fn position_waits_for_a_fix_then_retries_the_same_observation_until_commit() {
        use crate::flight::{LAT, LON, east_scale};
        use cu_gnss_payloads::{GeodeticPosition, GnssFixSolution};
        use cu_sensor_payloads::BarometerPayload;

        let (clock, _) = RobotClock::mock();
        let ctx = CuContext::from_runtime_metadata(clock, 0, 42, 0, &[]);
        let mut task = PositionBroadcast::default();
        let command = CuMsg::new(Some(Command {
            epoch: 12,
            start_tick: 0,
            restart: Some(Cue::Sphere),
        }));
        let mut track = crate::flight::Track::opening(42);
        let assignment = CuMsg::new(Some(Some(track)));
        let baro = CuMsg::new(Some(BarometerPayload::from_raw(101325., 25.)));
        let mut fix = GnssFixSolution {
            position: GeodeticPosition::from_degrees(LAT, LON + 2. / east_scale()),
            gnss_fix_ok: false,
            ..Default::default()
        };
        let mut gps = CuMsg::new(Some(fix));
        let mut out = CuMsg::default();
        task.process(&ctx, &(&command, &assignment, &baro, &gps), &mut out)
            .unwrap();
        assert!(out.payload().is_none());
        fix.gnss_fix_ok = true;
        gps.set_payload(fix);
        gps.tov = Tov::Time(CuTime::from_millis(10));
        task.process(
            &ctx,
            &(&CuMsg::default(), &assignment, &baro, &gps),
            &mut out,
        )
        .unwrap();
        let first = *out.payload().unwrap();
        assert_eq!((first.epoch, first.attempt), (12, 0));
        assert_eq!(first.xyz, [2000, 0, 0]);
        let time = out.tov;
        fix.position = GeodeticPosition::from_degrees(LAT, LON);
        gps.set_payload(fix);
        gps.tov = Tov::Time(CuTime::from_millis(30));
        for _ in 1..RETRY {
            task.process(&ctx, &(&command, &assignment, &baro, &gps), &mut out)
                .unwrap();
            assert!(out.payload().is_none());
        }
        task.process(&ctx, &(&command, &assignment, &baro, &gps), &mut out)
            .unwrap();
        let retry = out.payload().unwrap();
        assert_eq!((retry.attempt, retry.xyz, out.tov), (1, first.xyz, time));
        track.epoch = 12;
        let committed = CuMsg::new(Some(Some(track)));
        for _ in 0..=RETRY {
            task.process(&ctx, &(&command, &committed, &baro, &gps), &mut out)
                .unwrap();
            assert!(out.payload().is_none());
        }
        let next = CuMsg::new(Some(Command {
            epoch: 13,
            start_tick: 0,
            restart: None,
        }));
        task.process(&ctx, &(&next, &committed, &baro, &gps), &mut out)
            .unwrap();
        assert_eq!(out.payload().unwrap().xyz, [0; 3]);
    }

    #[test]
    fn shared_route_keeps_distinct_flight_cycles_and_senders() {
        let (mut fleet, mut net) = crate::tests::test_network();

        let mut seen = Vec::new();
        for epoch in [1, 2] {
            net.ground
                .as_mut()
                .unwrap()
                .broadcast(Command {
                    epoch: epoch - 1,
                    start_tick: 0,
                    restart: Some(Cue::Sphere),
                })
                .unwrap();
            for _ in 0..500 {
                fleet.step(None).unwrap();
                let batch = fleet.controllers[7].as_ref().unwrap().received();
                for msg in batch {
                    let p = msg.payload().unwrap();
                    let origin = msg.metadata.origin.as_ref().unwrap();
                    assert_eq!(origin.subsystem_code, crate::sim::drone_code());
                    if p.epoch == epoch && p.attempt == 0 {
                        seen.push((epoch, origin.instance_id as usize, origin.cl_id));
                    }
                }
                if [7, 42]
                    .iter()
                    .all(|id| seen.iter().any(|&(e, s, _)| e == epoch && s == *id))
                {
                    break;
                }
                std::thread::sleep(std::time::Duration::from_millis(1));
            }
        }
        for sender in [7, 42] {
            let cycles: Vec<_> = seen
                .iter()
                .filter(|(_, s, _)| *s == sender)
                .map(|(_, _, cl)| *cl)
                .collect();
            assert_eq!(cycles.len(), 2);
            assert!(cycles[1] > cycles[0]);
        }
    }

    #[test]
    fn loss_and_reordering_are_repeatable_per_receiver() {
        let link = |receiver| delay(42, 1, 0, 0, receiver);
        let first: Vec<_> = (1..COUNT).map(link).collect();
        assert_eq!(first, (1..COUNT).map(link).collect::<Vec<_>>());
        assert!(first.iter().flatten().all(|n| (1..=12).contains(n)));
        assert!((1..COUNT).any(|id| link(id).is_none() && delay(42, 1, 1, 0, id).is_some()));
        assert!(
            (1..COUNT).any(|id| matches!((link(id), delay(42, 1, 1, 0, id)),
            (Some(a), Some(b)) if a > RETRY + b))
        );
    }
}
