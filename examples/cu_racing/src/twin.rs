//! Copper Twin reconstructs the driver from UDP telemetry.
//! Each reset starts a fresh session at list zero, with no late joins.
mod instruments;
mod link;
use crate::console::{self, Timing};
use crate::missions::{MissionView, RACE, RaceData, Replay, SURVEY, Session, SurveyData};
use bevy::prelude::*;
use cu29::clock::RobotClockMock;
use cu29::curuntime::{RuntimeLifecycleEvent, RuntimeLifecycleRecord};
use cu29::logstream::{
    RecordKind, SessionEvent, SessionEventRef, StreamIdentity,
    capture::{CaptureDataSet, decode_capture},
    twin::LiveReplay,
};
pub use link::{Destination, Publisher};
use std::net::SocketAddr;

#[derive(Default)]
pub struct Receiver {
    link: Option<link::Link>,
    replay: Option<(Replay, RobotClockMock)>,
    identity: Option<StreamIdentity>,
    run: Option<u64>,
    mission_id: Option<u32>,
    started: Option<u64>,
    stopped: Option<u64>,
    events: Vec<(&'static str, u64)>,
    interrupted: bool,
    last_packet: Option<std::time::Instant>,
    next_list: u64,
    points: Vec<Vec3>,
    status: &'static str,
    count: u64,
    instruments: instruments::Instruments,
    pub(crate) timing: Timing,
    pub command: Option<crate::car::Controls>,
}

impl Receiver {
    pub fn bind(addr: SocketAddr) -> Self {
        Self {
            link: Some(link::Link::bind(addr).expect("bind Twin UDP socket")),
            ..Self::default()
        }
    }
    pub fn destination(&self) -> Destination {
        Destination(self.link.as_ref().unwrap().address())
    }
    pub fn mission(&self) -> Option<MissionView<'_>> {
        self.replay.as_ref().map(|(app, _)| app.view().0)
    }
    pub fn update(&mut self) {
        let Some(mut link) = self.link.take() else {
            return;
        };
        if let Err(error) = link.drain(self) {
            eprintln!("Twin replay interrupted: {error}");
            self.status = "Telemetry gap — reset to restart";
            self.interrupted = true;
        }
        self.link = Some(link);
    }

    fn mission_name(&self) -> &'static str {
        if self.interrupted {
            return "GAP";
        }
        if self.stopped.is_some() {
            return "STOPPED";
        }
        if self.last_packet.is_some_and(|t| t.elapsed().as_secs() >= 2) {
            return "OFFLINE";
        }
        match (self.mission_id, self.started) {
            (Some(SURVEY), Some(_)) => "SURVEY",
            (Some(RACE), Some(_)) => "RACE",
            _ => "WAITING",
        }
    }

    #[cfg(test)]
    pub fn race_lists(&self) -> u64 {
        assert_eq!(self.mission_id, Some(RACE));
        self.next_list
    }

    #[cfg(test)]
    pub fn assert_transition(&self) {
        assert_eq!(self.mission_id, Some(RACE));
        assert_eq!(self.events.len(), 3);
        assert_eq!(self.events[0], ("Survey started", 0));
        assert_eq!(self.events[1].0, "Survey stopped");
        assert_eq!(self.events[2].0, "Race started");
        assert_eq!(self.events[1].1, self.events[2].1);
        assert_eq!(self.next_list, 1);
    }

    fn receive(&mut self, event: SessionEventRef<'_>) -> Result<(), String> {
        if self.interrupted && !matches!(event, SessionEvent::Manifest(_)) {
            return Ok(());
        }
        match event {
            SessionEvent::Manifest(received) => {
                let manifest = received.manifest();
                let index = manifest.context.mission_index;
                let schema = match index {
                    SURVEY => SurveyData::stream_schema(),
                    RACE => RaceData::stream_schema(),
                    _ => return Err("Unknown mission".into()),
                };
                if manifest.application_schema != schema {
                    return Err("Controller schema mismatch".into());
                }
                if index == SURVEY {
                    *self = Self::default();
                    self.run = Some(manifest.context.run_id);
                } else if self.run != Some(manifest.context.run_id) || self.stopped.is_none() {
                    return Err("Missing survey boundary".into());
                }
                self.identity = Some(manifest.identity);
                self.stopped = None;
                self.mission_id = Some(index);
                self.started = None;
                self.next_list = 0;
            }
            SessionEvent::Object { identity, record }
                if Some(identity) == self.identity
                    && record.decoded().kind == RecordKind::Lifecycle =>
            {
                let (record, _): (RuntimeLifecycleRecord, _) = bincode::decode_from_slice(
                    record.decoded().payload,
                    bincode::config::standard(),
                )
                .map_err(|e| e.to_string())?;
                let time = record.timestamp.as_millis();
                match record.event {
                    RuntimeLifecycleEvent::MissionStarted if self.started.is_none() => {
                        let session = if self.mission_id == Some(SURVEY) {
                            Replay::new(record.timestamp).map_err(|e| e.to_string())?
                        } else {
                            let (survey, clock) =
                                self.replay.take().ok_or("Missing survey replay")?;
                            (survey.into_race().map_err(|e| e.to_string())?, clock)
                        };
                        self.replay = Some(session);
                        self.started = Some(time);
                        self.events.push((
                            if self.mission_id == Some(SURVEY) {
                                "Survey started"
                            } else {
                                "Race started"
                            },
                            time,
                        ));
                    }
                    RuntimeLifecycleEvent::MissionStopped { .. } if self.stopped.is_none() => {
                        self.stopped = Some(time);
                        self.events.push((
                            if self.mission_id == Some(SURVEY) {
                                "Survey stopped"
                            } else {
                                "Race stopped"
                            },
                            time,
                        ));
                    }
                    _ => {}
                }
            }
            SessionEvent::ContinuousRecord { identity, record }
                if Some(identity) == self.identity =>
            {
                if self.started.is_none() {
                    return Err("Missing mission start".into());
                }
                let (app, clock) = self.replay.as_mut().ok_or("No replay")?;
                macro_rules! replay {
                    ($driver:ident,$data:ty) => {{
                        let (capture, _) = decode_capture::<$data>(record.decoded().payload)
                            .map_err(|e| e.to_string())?;
                        let mut list = capture.copperlist;
                        if list.id != self.next_list {
                            return Err(format!(
                                "expected list {}, got {}",
                                self.next_list, list.id
                            ));
                        }
                        #[cfg(test)]
                        assert!(list.msgs.get_drive_output().payload().is_none());
                        $driver
                            .replay_capture(clock, &mut list, None)
                            .map_err(|e| e.to_string())?;
                        self.command = list
                            .msgs
                            .get_drive_output()
                            .payload()
                            .copied()
                            .map(crate::control::actuation::controls);
                        self.instruments.sample(
                            self.command,
                            list.msgs.get_vesc_rx_feedback().payload().copied(),
                        );
                        let (state, status) = app.view();
                        self.status = status;
                        if let cu29::prelude::Tov::Time(time) = list.msgs.get_vesc_rx_feedback().tov
                        {
                            self.timing.sample(time.as_millis(), &state);
                        }
                        if let Some(scan) = list.msgs.get_laser_output().payload() {
                            console::project_scan(
                                &mut self.points,
                                scan,
                                state.position,
                                state.rotation,
                            );
                        }
                    }};
                }
                match app {
                    Session::Survey(driver, _) => replay!(driver, SurveyData),
                    Session::Race(driver) => replay!(driver, RaceData),
                }
                self.last_packet = Some(std::time::Instant::now());
                self.count += 1;
                self.next_list += 1;
            }
            SessionEvent::Gap { gap, .. } => {
                return Err(format!("Lost lists {}..{}", gap.first_id, gap.last_id));
            }
            _ => {}
        }
        Ok(())
    }
}

impl Receiver {
    pub(crate) fn command(&self) -> crate::car::Controls {
        self.command.unwrap_or_default()
    }
    pub(crate) fn speed(&self) -> f32 {
        self.mission().map_or(0., |m| m.velocity.length())
    }
    pub(crate) fn timing(&self) -> &Timing {
        &self.timing
    }
    pub(crate) fn completed(&self) -> u64 {
        self.count
    }
    pub(crate) fn points(&self) -> &[Vec3] {
        &self.points
    }
    pub(crate) fn status(&self) -> &'static str {
        if self.mission().is_some_and(|m| m.stopped) {
            "STOPPED"
        } else {
            self.mission_name()
        }
    }
}

pub fn viewer(app: &mut App) {
    app.add_plugins(console::viewer)
        .add_systems(Update, receive.before(console::DisplaySet));
}

fn receive(mut receiver: NonSendMut<Receiver>, mut window: Single<&mut Window>) {
    receiver.update();
    window.title = format!(
        "Copper Racing   /   {}   /   {}   /   {} lists   /   {} ICP pairs",
        receiver.status(),
        receiver.status,
        receiver.count,
        receiver.mission().map_or(0, |m| m.matches.len())
    );
}
