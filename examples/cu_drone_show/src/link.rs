//! Zenoh channels shared by the drones and ground station.
use crate::epoch::{Command, Display, Position, Report};
use crate::traffic::Observation;
#[cfg(not(target_arch = "wasm32"))]
use cu_zenoh_bridge::ZenohBridge;
use cu29::prelude::*;
#[cfg(not(target_arch = "wasm32"))]
use std::time::{Duration, Instant};
#[cfg(target_arch = "wasm32")]
use web_time::{Duration, Instant};
#[cfg(not(target_arch = "wasm32"))]
use zenoh::Session;

pub type Reports = CuRxBatch<Report, { crate::COUNT * 4 }>;
pub type Positions = CuRxBatch<Position, { crate::COUNT * 4 }>;
pub type Motions = CuRxBatch<Observation, { crate::COUNT * 2 }>;

pub const LIVE: &str = "show/live";
pub type Membership = cu_membership!(crate::COUNT);

/// Identify the sending drone once, from the Copper envelope.
pub fn drone_sample<T: CuMsgPayload>(subsystem: u16, msg: &CuMsg<T>) -> Option<(usize, &T)> {
    let origin = msg.metadata.origin.as_ref()?;
    let id = origin.instance_id as usize;
    if origin.subsystem_code != subsystem || id >= crate::COUNT {
        return None;
    }
    Some((id, msg.payload()?))
}

tx_channels! {
    pub struct Tx : TxId {
        raft_tx => cu_raft::RaftMessage,
        vote_tx => crate::consensus::PlanVote,
        motion_tx => Observation,
        command_out => Command,
        position_tx => Position,
        color_tx => Report,
    }
}
rx_channels! {
    pub struct Rx : RxId {
        membership => Membership = LIVE,
        raft_rx => cu_raft::RaftMessage,
        vote_rx => crate::consensus::PlanVote,
        motion_rx => Observation,
        command_in => Command,
        position_rx => Position,
        color_rx => Report,
    }
}
#[cfg(target_arch = "wasm32")]
pub use crate::bus::Bridge;
#[cfg(not(target_arch = "wasm32"))]
pub type Bridge = ZenohBridge<Tx, Rx, { 16 * 1024 * 1024 }, { size_of::<Membership>() }>;

#[copper_runtime(config = "multi_copper.ron", subsystem = "ground", sim_mode = true)]
struct Station {}
#[cfg(feature = "resim")]
pub(crate) use default::CuStampedDataSet as GroundData;
#[cfg(any(feature = "resim", all(test, feature = "record")))]
pub(crate) use default::Station as GroundReplay;

pub fn operator_cue(msg: &CuMsg<Command>) -> Option<Command> {
    let origin = msg.metadata.origin.as_ref()?;
    if origin.subsystem_code != Station::subsystem().code() || origin.instance_id != 0 {
        return None;
    }
    msg.payload().copied()
}

fn idle(step: default::SimStep<'_>) -> SimOverride {
    match step {
        default::SimStep::Operator(CuTaskCallbackState::Process(_, out)) => {
            out.clear_payload();
            SimOverride::ExecutedBySim
        }
        default::SimStep::ZenohTxCommandOut { msg, .. } if msg.payload().is_none() => {
            SimOverride::ExecutedBySim
        }
        _ => SimOverride::ExecuteByRuntime,
    }
}

pub struct Ground {
    clock: RobotClock,
    display: Display,
    app: cu29::app::CuSimAppLifecycle<NoopSectionStorage, NoopLogger, Station, cu29::app::Running>,
}

impl Ground {
    pub fn new(
        clock: RobotClock,
        #[cfg(not(target_arch = "wasm32"))] session: &Session,
        seed: u64,
        recording: Option<&std::path::Path>,
    ) -> CuResult<Self> {
        let mut setup = idle;
        let builder = Station::builder()
            .with_clock(clock.clone())
            .with_sim_callback(&mut setup);
        let app = match recording {
            Some(dir) => builder
                .with_log_path(dir.join("ground-0.copper"), None)?
                .build()?
                .into_inner(),
            None => builder.build()?.into_inner(),
        };
        #[cfg(not(target_arch = "wasm32"))]
        let app = {
            let mut app = app;
            app.copper_runtime_mut()
                .bridges
                .0
                .set_shared_sessions(session, session)?;
            app
        };

        let mut app = cu29::app::CuSimAppLifecycle::new(app).start(&mut idle)?;
        // Discovery can arrive in pieces. Establish a baseline before the
        // operator can fail a drone, including on the very first tick.
        let deadline = Instant::now() + Duration::from_secs(3);
        let mut ready = false;
        while !ready {
            app.run_one_iteration(&mut |step| match step {
                default::SimStep::Display(CuTaskCallbackState::Process((_, view), _)) => {
                    ready = view.payload().is_some_and(crate::consensus::full_roster);
                    SimOverride::ExecutedBySim
                }
                other => idle(other),
            })?;
            if !ready {
                if Instant::now() >= deadline {
                    return Err("Ground station membership discovery timed out".into());
                }
                #[cfg(target_arch = "wasm32")]
                return Err("Incomplete in-memory fleet at startup".into());
                #[cfg(not(target_arch = "wasm32"))]
                std::thread::sleep(Duration::from_millis(1));
            }
        }
        Ok(Self {
            app,
            clock,
            display: Display::new(seed),
        })
    }

    // Both broadcast and poll consume telemetry on the same bridge iteration.
    fn cycle(&mut self, command: Option<Command>) -> CuResult<()> {
        let time = self.clock.now();
        self.app
            .run_one_iteration(&mut |step| match (step, command) {
                (
                    default::SimStep::Operator(CuTaskCallbackState::Process(_, out)),
                    Some(command),
                ) => {
                    out.set_payload(command);
                    out.tov = Tov::Time(time);
                    SimOverride::ExecutedBySim
                }
                (default::SimStep::Display(CuTaskCallbackState::Process((report, view), _)), _) => {
                    self.display.update(time, report, view);
                    SimOverride::ExecutedBySim
                }
                (other, _) => idle(other),
            })
    }

    pub fn broadcast(&mut self, command: Command) -> CuResult<()> {
        self.cycle(Some(command))
    }

    pub fn poll(&mut self) -> CuResult<&crate::radio::Status> {
        self.cycle(None)?;
        Ok(self.display.status())
    }
}

#[cfg(all(test, feature = "record"))]
pub(crate) fn check_ground_recording(
    dir: &std::path::Path,
    session: &Session,
    expected: &crate::radio::Status,
) -> CuResult<()> {
    fn replay(
        cl: &default::CuList,
        _: RobotClock,
        _: RobotClockMock,
    ) -> Box<dyn for<'a> FnMut(default::SimStep<'a>) -> SimOverride + '_> {
        Box::new(move |step| {
            if let default::SimStep::ZenohTxCommandOut { msg, .. } = &step {
                assert_eq!(msg.payload(), cl.msgs.get_operator_output().payload());
            }
            default::recorded_debug_replay_step(step, cl)
        })
    }
    let (clock, mock) = RobotClock::mock();
    let mut app = Station::builder()
        .with_clock(clock.clone())
        .with_sim_callback(&mut idle)
        .build()?
        .into_inner();
    app.copper_runtime_mut()
        .bridges
        .0
        .set_shared_sessions(session, session)?;
    let mut debug = CuDebugSession::<_, _, _, _, NoopSectionStorage, NoopLogger>::from_log(
        &dir.join("ground-0.copper"),
        app,
        clock,
        mock,
        replay,
        cu29::simulation::recorded_copperlist_timestamp,
    )?;
    let last = debug.total_entries() - 1;
    // The display is outside Copper. Rebuild it from the recorded inputs
    // after the initial membership handshake, just as Ground does live.
    let mut display = Display::new(42);
    let mut ready = false;
    let mut commands = 0;
    for idx in 0..=last {
        let cl = debug.cl_at(idx)?.unwrap();
        let view = cl.msgs.get_zenoh_rx_membership();
        if !ready {
            ready = view.payload().is_some_and(crate::consensus::full_roster);
            continue;
        }
        let time = cu29::simulation::recorded_copperlist_timestamp(&cl).unwrap();
        display.update(time, cl.msgs.get_zenoh_rx_color_rx(), view);
        if let Some(request) = cl.msgs.get_operator_output().payload() {
            assert_eq!(request.restart, Some(crate::Cue::Cube));
            commands += 1;
        }
    }
    assert_eq!(commands, 1);
    let encode = |status: &crate::radio::Status| {
        cu29::bincode::encode_to_vec(status, cu29::bincode::config::standard()).unwrap()
    };
    assert_eq!(encode(display.status()), encode(expected));
    assert_eq!(debug.goto_cl(last as u64)?.keyframe_culistid, Some(120));
    debug.goto_cl(0)?;
    Ok(())
}

#[cfg(feature = "resim")]
pub fn ground_callback(
    cl: &default::CuList,
    _: RobotClock,
    _: RobotClockMock,
) -> Box<dyn for<'a> FnMut(default::SimStep<'a>) -> SimOverride + '_> {
    Box::new(move |step| default::recorded_debug_replay_step(step, cl))
}

#[cfg(feature = "resim")]
pub fn ground_replay() -> CuResult<(GroundReplay, RobotClock, RobotClockMock)> {
    let (clock, mock) = RobotClock::mock();
    let app = Station::builder()
        .with_clock(clock.clone())
        .with_sim_callback(&mut idle)
        .build()?
        .into_inner();
    Ok((app, clock, mock))
}
