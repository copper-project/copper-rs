//! Zenoh channels shared by the drones and ground station.
use crate::epoch::{Command, Position, Report};
use crate::traffic::Observation;
use cu_zenoh_bridge::ZenohBridge;
use cu29::prelude::*;
use std::time::{Duration, Instant};
use zenoh::Session;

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
pub type Bridge = ZenohBridge<Tx, Rx, { 16 * 1024 * 1024 }, { size_of::<Membership>() }>;

#[copper_runtime(config = "multi_copper.ron", subsystem = "ground", sim_mode = true)]
struct Station {}

pub fn ground_code() -> u16 {
    Station::subsystem().code()
}

fn cycle(step: default::SimStep<'_>) -> SimOverride {
    match step {
        default::SimStep::ZenohTxCommandOut { msg, .. } if msg.payload().is_none() => {
            SimOverride::ExecutedBySim
        }
        _ => SimOverride::ExecuteByRuntime,
    }
}

pub struct Ground {
    app: cu29::app::CuSimAppLifecycle<NoopSectionStorage, NoopLogger, Station, cu29::app::Running>,
}

impl Ground {
    pub fn new(clock: RobotClock, session: &Session, seed: u64) -> CuResult<Self> {
        let mut app = Station::builder()
            .with_clock(clock)
            .with_sim_callback(&mut cycle)
            .build()?
            .into_inner();
        let runtime = app.copper_runtime_mut();
        runtime.bridges.0.set_shared_sessions(session, session)?;
        runtime.tasks.0.seed = seed;

        let mut app = cu29::app::CuSimAppLifecycle::new(app).start(&mut cycle)?;
        // Discovery can arrive in pieces. Establish a baseline before the
        // operator can fail a drone, including on the very first tick.
        let deadline = Instant::now() + Duration::from_secs(3);
        let mut ready = false;
        while !ready {
            app.run_one_iteration(&mut |step| match step {
                default::SimStep::Console(CuTaskCallbackState::Process((_, view), _)) => {
                    ready = view.payload().is_some_and(crate::consensus::full_roster);
                    SimOverride::ExecutedBySim
                }
                other => cycle(other),
            })?;
            if !ready {
                if Instant::now() >= deadline {
                    return Err("Ground station membership discovery timed out".into());
                }
                std::thread::sleep(Duration::from_millis(1));
            }
        }
        Ok(Self { app })
    }

    pub fn broadcast(&mut self, command: Command) -> CuResult<()> {
        *self.app.inner().tasks().0.command.lock() = Some(command);
        self.app.run_one_iteration(&mut cycle)
    }

    pub fn poll(&mut self) -> CuResult<&crate::radio::Status> {
        // Bound each poll by the receive ring even under sustained traffic.
        for _ in 0..crate::COUNT * 4 {
            self.app.run_one_iteration(&mut cycle)?;
            if !self.app.inner().tasks().0.received {
                break;
            }
        }
        Ok(&self.app.inner().tasks().0.status)
    }
}
