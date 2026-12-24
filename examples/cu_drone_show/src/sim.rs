//! Host preview. Each drone has a Copper runtime and a simulated airframe.
//! Only this module supplies sensor truth and reads actuator commands.
#[cfg(feature = "resim")]
pub mod resim;
#[path = "sim/sources.rs"]
pub mod sources;

use crate::epoch::Position;
use crate::flight::{
    DT, GRAVITY, HOVER_DRIVE, HZ, LAT, LON, Light, NORTH_SCALE, Track, east_scale,
};
use crate::traffic::Observation;
use crate::{Cue, formation::COUNT, wind::Gust};
use cu_gnss_payloads::{GeodeticPosition, GnssFixSolution, GnssFixType};
use cu_sensor_payloads::{BarometerPayload, MagnetometerPayload};
use cu29::prelude::*;
use cu29::units::si::{f32::Velocity, length::meter, velocity::meter_per_second};
use fc::ImuPayload;
use glam::{Quat, Vec3};
#[cfg(not(target_arch = "wasm32"))]
use rayon::prelude::*;
#[cfg(not(target_arch = "wasm32"))]
use std::time::{Duration, Instant};
#[cfg(target_arch = "wasm32")]
use web_time::{Duration, Instant};

const HOVER_RPM: f32 = 5850.;
// Radians/s² per unit of differential thrust relative to hover.
const ANGULAR_ACCELERATION: f32 = 900.;
pub type Command = [f32; 4];

#[copper_runtime(
    config = "multi_copper.ron",
    subsystem = "drone",
    sim_mode = true,
    ignore_resources = true
)]
struct Controller {}

pub fn drone_code() -> u16 {
    Controller::subsystem().code()
}

fn lifecycle(_: default::SimStep<'_>) -> SimOverride {
    SimOverride::ExecuteByRuntime
}

type RunningController =
    cu29::app::CuSimAppLifecycle<NoopSectionStorage, NoopLogger, Controller, cu29::app::Running>;

pub struct DroneRuntime {
    app: RunningController,
    ctx: CuContext,
    pending_motion: Vec<(u64, CuMsg<Observation>)>,
    delayed: Vec<(u64, CuMsg<Position>)>,
    #[cfg(test)]
    received: Vec<CuMsg<Position>>,
    #[cfg(test)]
    pub drop_next_commit: bool,
    cycle: u64,
    seed: u64,
    interlock: Interlock,
    #[cfg(test)]
    test_commit: Option<crate::planning::PlanCommit>,
}

impl DroneRuntime {
    #[cfg(test)]
    pub fn received(&self) -> &[CuMsg<Position>] {
        &self.received
    }

    fn discover_roster(&mut self, body: Body, time: CuTime, deadline: Instant) -> CuResult<Light> {
        let mut ready = false;
        loop {
            let (_, light) =
                run_drone_iteration(self, Sample { body, time }, Iteration::Startup(&mut ready))?;
            if ready {
                return Ok(light);
            }
            if Instant::now() >= deadline {
                return Err(CuError::from(format!(
                    "Zenoh liveliness startup timed out for drone {}",
                    self.ctx.instance_id()
                )));
            }
            #[cfg(target_arch = "wasm32")]
            return Err("Incomplete in-memory fleet at startup".into());
            #[cfg(not(target_arch = "wasm32"))]
            std::thread::sleep(Duration::from_millis(1));
        }
    }
}

/// Simulated local supervisor. Only the published arming input identifies
/// a parked epoch. The preview and ground station can lag behind it.
#[derive(Default)]
struct Interlock {
    parked: Option<u64>,
    permitted: bool,
}

impl Interlock {
    fn observe(&mut self, track: Option<&Track>) {
        // Simulate local consent only on a new committed staged launch.
        // No drone needs a separate copy of the operator's packet.
        if let (Some(epoch), Some(t)) = (self.parked, track)
            && t.epoch > epoch
            && t.cue == Cue::Cube
            && t.staged
            && !t.launch_inhibited
        {
            self.permitted = true;
        }
        self.parked = track.filter(|t| t.cue == Cue::Parked).map(|t| t.epoch);
        if track.is_none() || self.parked.is_some() {
            self.permitted = false;
        }
    }
}

// Simulation boundary only. Move whole envelopes through the delay queue so that
// delivered batches retain their original CopperList dependencies and timestamps.
fn radio_delay<T: CuMsgPayload, const N: usize>(
    msg: &mut CuMsg<CuRxBatch<T, N>>,
    queue: &mut Vec<(u64, CuMsg<T>)>,
    now: u64,
    due: impl Fn(usize, &T) -> Option<u64>,
) {
    if let Some(batch) = msg.payload_mut() {
        for sample in batch.0.drain(..) {
            if let (Some(origin), Some(payload)) = (&sample.metadata.origin, sample.payload())
                && let Some(at) = due(origin.instance_id as usize, payload)
            {
                queue.push((at, sample));
            }
        }
    }
    for (_, sample) in queue.extract_if(.., |(at, _)| *at <= now).take(N) {
        msg.payload_mut().get_or_insert_default().0.push(sample);
    }
    if msg.payload().is_some_and(CuArrayVec::is_empty) {
        msg.clear_payload();
    }
}

fn controller(
    id: usize,
    seed: u64,
    config: CuConfig,
    clock: RobotClock,
    #[cfg(not(target_arch = "wasm32"))] session: &zenoh::Session,
    recording: Option<&std::path::Path>,
) -> CuResult<DroneRuntime> {
    let mut setup = lifecycle;
    let builder = Controller::builder()
        .with_clock(clock.clone())
        .with_config(config)
        .with_instance_id(id as u32)
        .with_sim_callback(&mut setup);
    let mut app = match recording {
        Some(dir) => builder
            .with_log_path(dir.join(format!("drone-{id}.copper")), None)?
            .build()?
            .into_inner(),
        None => builder.build()?.into_inner(),
    };
    #[cfg(not(target_arch = "wasm32"))]
    app.copper_runtime_mut()
        .bridges
        .0
        .set_shared_sessions(session, session)?;
    let ctx = CuContext::from_runtime_metadata(
        clock,
        0,
        id as u32,
        app.copper_runtime_mut().subsystem_code(),
        &[],
    );
    let app = cu29::app::CuSimAppLifecycle::new(app).start(&mut lifecycle)?;
    Ok(DroneRuntime {
        app,
        ctx,
        pending_motion: Vec::new(),
        #[cfg(test)]
        received: Vec::new(),
        #[cfg(test)]
        drop_next_commit: false,
        delayed: Vec::new(),
        cycle: 0,
        seed,
        interlock: Interlock::default(),
        #[cfg(test)]
        test_commit: None,
    })
}

struct Sample {
    body: Body,
    time: CuTime,
}

impl Sample {
    fn fix(&self) -> GnssFixSolution {
        let body = self.body;
        let p = body.position;
        let v = body.velocity;
        GnssFixSolution {
            fix_type: GnssFixType::Fix3D,
            gnss_fix_ok: true,
            position: GeodeticPosition::from_degrees(
                LAT - f64::from(p.z) / NORTH_SCALE,
                LON + f64::from(p.x) / east_scale(),
            ),
            velocity_east: Velocity::new::<meter_per_second>(v.x),
            velocity_north: Velocity::new::<meter_per_second>(-v.z),
            velocity_down: Velocity::new::<meter_per_second>(-v.y),
            ..Default::default()
        }
    }

    fn barometer(&self) -> BarometerPayload {
        let pressure = 101_325. * (1. - f64::from(self.body.position.y) / 44_330.).powf(5.255);
        BarometerPayload::from_raw(pressure as f32, 25.)
    }

    fn imu(&self) -> ImuPayload {
        let body = self.body;
        let accel = body.rotation.inverse() * (-GRAVITY * Vec3::Y - body.acceleration);
        ImuPayload::from_raw([-accel.z, accel.x, -accel.y], body.rates.to_array(), 29.)
    }

    fn magnetometer(&self) -> MagnetometerPayload {
        // Forward, right, down. CuAhrs expects mirrored magnetic Y.
        let mag = self.body.rotation.inverse() * Vec3::new(0., -45., -20.);
        MagnetometerPayload::from_raw([-mag.z, -mag.x, -mag.y])
    }
}

// A refresh consumes membership and updates the lamps without advancing Raft
// or the flight controllers.
// Base these choices on Copper inputs so a debugger can repeat the same tick.
fn runs(flight: bool, step: &default::SimStep<'_>) -> bool {
    use default::SimStep::*;
    match step {
        // Copper checkpoints each bridge in postprocess, even on paused ticks.
        ZenohBridge(_) | BdshotBridge(_) => true,
        DelayedInputs(_)
        | Commit(_)
        | Consensus(_)
        | Permission(_)
        | Arming(_)
        | Lighting(_)
        | Lamp(_)
        | Color(_)
        | ZenohTxColorTx { .. } => true,
        Peers(_)
        | Assignment(_)
        | Position(_)
        | Dps310(_)
        | GnssUblox(_)
        | ZenohRxMembership { .. }
        | ZenohRxCommandIn { .. }
        | ZenohRxPositionRx { .. }
        | ZenohRxMotionRx { .. }
        | ZenohRxPositionRxReceived(_)
        | ZenohRxMotionRxReceived(_)
        | ZenohTxPositionTx { .. } => true,
        Traffic(CuTaskCallbackState::Process((_, _, _, membership), _))
            if membership.payload().is_some() =>
        {
            true
        }
        _ => flight,
    }
}

/// Use this callback for debugger state replay. The generated callback handles
/// recorded sources and bridge traffic, while `runs` preserves paused tasks.
#[allow(dead_code)]
pub fn replay_step(step: default::SimStep<'_>, cl: &default::CuList) -> SimOverride {
    // Only flight iterations sample the IMU.
    let flight = cl.msgs.get_bmi_088_output().payload().is_some();
    if !flight && let default::SimStep::Commit(CuTaskCallbackState::Process(_, out)) = step {
        out.0.clone_from(cl.msgs.get_commit_output_0());
        out.1.clone_from(cl.msgs.get_commit_output_1());
        return SimOverride::ExecutedBySim;
    }
    if !runs(flight, &step) {
        // Restore skipped slots on rewind.
        let _ = default::recorded_replay_step(step, cl);
        return SimOverride::ExecutedBySim;
    }
    default::recorded_debug_replay_step(step, cl)
}

enum Iteration<'a> {
    Startup(&'a mut bool),
    #[cfg(test)]
    Refresh(Option<Track>),
    Flight(&'a mut Option<Track>),
}

// Each controller gets its own callback over one frozen drone sample.
// Only simulated inputs and outputs are overridden during flight.
fn run_drone_iteration(
    drone: &mut DroneRuntime,
    sample: Sample,
    mut iteration: Iteration<'_>,
) -> CuResult<(Option<Command>, Light)> {
    use CuTaskCallbackState::Process;
    let mut light = None;
    let mut throttle = [None; 4];
    let mut armed = false;

    let own = drone.ctx.instance_id() as usize;
    let now = crate::epoch::flight_tick(&drone.ctx);
    let seed = drone.seed;
    drone.cycle += 1;
    let cycle = drone.cycle;
    let flight = matches!(iteration, Iteration::Flight(_));
    let app = &mut drone.app;
    app.run_one_iteration(&mut |step| match step {
        ref step if !runs(flight, step) => SimOverride::ExecutedBySim,
        default::SimStep::ZenohTxMotionTx { msg, .. } if msg.payload().is_none() => {
            SimOverride::ExecutedBySim
        }
        default::SimStep::ZenohTxPositionTx { msg, .. } => {
            if msg.payload().is_some() {
                SimOverride::ExecuteByRuntime
            } else {
                SimOverride::ExecutedBySim
            }
        }
        default::SimStep::ZenohTxColorTx { msg, .. } => {
            if msg.payload().is_some() {
                SimOverride::ExecuteByRuntime
            } else {
                SimOverride::ExecutedBySim
            }
        }
        // Discovery and lamp refresh do not consume a flight interval.
        default::SimStep::Commit(Process(_, out)) if !flight => {
            let track = match iteration {
                Iteration::Startup(_) => Some(Track::opening(own)),
                #[cfg(test)]
                Iteration::Refresh(track) => track,
                Iteration::Flight(_) => unreachable!(),
            };
            out.0.set_payload(track);
            out.0.tov = Tov::Time(sample.time);
            out.1.clear_payload();
            SimOverride::ExecutedBySim
        }
        #[cfg(test)]
        default::SimStep::Commit(Process((proposal, commit, command, baro, fix), out))
            if drone.test_commit.is_some() =>
        {
            let missing = CuMsg::default();
            let commit = if drone.drop_next_commit && commit.payload().is_some() {
                drone.drop_next_commit = false;
                &missing
            } else {
                commit
            };
            match drone.test_commit.as_mut().unwrap().process(
                &drone.ctx,
                &(proposal, commit, command, baro, fix),
                out,
            ) {
                Ok(()) => SimOverride::ExecutedBySim,
                Err(err) => SimOverride::Errored(err.to_string()),
            }
        }
        default::SimStep::ZenohRxPositionRxReceived(msg) => {
            #[cfg(test)]
            {
                drone.received.clear();
                if let Some(batch) = msg.payload() {
                    drone.received.extend_from_slice(&batch.0);
                }
            }
            radio_delay(msg, &mut drone.delayed, cycle, |sender, p| {
                crate::epoch::delay(seed, p.epoch, p.attempt, sender, own).map(|d| cycle + d)
            });
            SimOverride::ExecutedBySim
        }
        default::SimStep::ZenohRxMotionRxReceived(msg) => {
            radio_delay(msg, &mut drone.pending_motion, now, |sender, obs| {
                if sender == own || obs.tick > now {
                    return None;
                }
                crate::epoch::delay(seed, obs.tick, 0, sender, own).map(|d| obs.tick + d)
            });
            SimOverride::ExecutedBySim
        }
        default::SimStep::Consensus(Process((membership, ..), _)) => {
            if let Iteration::Startup(ready) = &mut iteration {
                **ready = membership
                    .payload()
                    .is_some_and(crate::consensus::full_roster);
            }
            SimOverride::ExecuteByRuntime
        }
        default::SimStep::Lamp(Process(input, _)) => {
            light = input.payload().copied();
            SimOverride::ExecuteByRuntime
        }
        default::SimStep::Permission(Process(_, out)) => {
            out.set_payload(drone.interlock.permitted);
            out.tov = Tov::Time(drone.ctx.now());
            SimOverride::ExecutedBySim
        }
        default::SimStep::Arming(Process((_, active), _)) => {
            let track = active.payload().and_then(Option::as_ref);
            drone.interlock.observe(track);
            if let Iteration::Flight(mirror) = &mut iteration {
                **mirror = track.copied();
            }
            SimOverride::ExecuteByRuntime
        }
        default::SimStep::Guidance(Process((_, _, _, _, arming, _), _)) => {
            armed = arming.payload() == Some(&true);
            SimOverride::ExecuteByRuntime
        }
        default::SimStep::Dps310(Process(_, out)) => {
            out.set_payload(sample.barometer());
            out.tov = Tov::Time(sample.time);
            SimOverride::ExecutedBySim
        }
        default::SimStep::GnssUblox(Process(_, out)) => {
            out.1.set_payload(sample.fix());
            out.1.tov = Tov::Time(sample.time);
            SimOverride::ExecutedBySim
        }
        default::SimStep::Bmi088(Process(_, out)) => {
            out.set_payload(sample.imu());
            out.tov = Tov::Time(sample.time);
            SimOverride::ExecutedBySim
        }
        default::SimStep::Ist8310(Process(_, out)) => {
            out.set_payload(sample.magnetometer());
            out.tov = Tov::Time(sample.time);
            SimOverride::ExecutedBySim
        }
        default::SimStep::BdshotTxEsc0Tx { msg, .. } => {
            throttle[0] = msg.payload().map(|esc| esc.throttle);
            SimOverride::ExecuteByRuntime
        }
        default::SimStep::BdshotTxEsc1Tx { msg, .. } => {
            throttle[1] = msg.payload().map(|esc| esc.throttle);
            SimOverride::ExecuteByRuntime
        }
        default::SimStep::BdshotTxEsc2Tx { msg, .. } => {
            throttle[2] = msg.payload().map(|esc| esc.throttle);
            SimOverride::ExecuteByRuntime
        }
        default::SimStep::BdshotTxEsc3Tx { msg, .. } => {
            throttle[3] = msg.payload().map(|esc| esc.throttle);
            SimOverride::ExecuteByRuntime
        }
        other => lifecycle(other),
    })?;
    Ok((
        if armed {
            Some(rotor_rpm(throttle).ok_or_else(|| CuError::from("No motor command"))?)
        } else {
            None
        },
        light.ok_or_else(|| CuError::from("No lamp command"))?,
    ))
}

fn rotor_rpm(throttle: [Option<u16>; 4]) -> Option<Command> {
    // QuadX sends rear right, front right, rear left, front left.
    // HUBS uses the reverse order. Require all four channels from this tick.
    let [Some(rr), Some(fr), Some(rl), Some(fl)] = throttle else {
        return None;
    };
    Some([fl, rl, fr, rr].map(|raw| {
        let drive = f32::from(raw) / 2047.;
        HOVER_RPM * (drive / HOVER_DRIVE).sqrt()
    }))
}

#[derive(Clone, Copy)]
pub struct Body {
    pub position: Vec3,
    pub velocity: Vec3,
    pub rotation: Quat,
    pub rpm: Command,
    acceleration: Vec3,
    rates: Vec3,
}

impl Body {
    fn integrate(&mut self, rpm: Command, gust: Option<Gust>) {
        self.rpm = rpm;
        let mut collective = 0.;
        let mut torque = Vec3::ZERO;
        for (hub, speed) in super::rotors::HUBS.into_iter().zip(rpm) {
            let force = 0.25 * (speed / HOVER_RPM).powi(2);
            collective += force;
            // Props-out QuadX couples diagonal motor pairs to yaw.
            let x = hub.x.signum();
            let z = hub.z.signum();
            torque += Vec3::new(-x, -z, x * z) * force;
        }
        // Rotor reaction torque is weaker than differential thrust.
        let mut angular = torque * Vec3::new(ANGULAR_ACCELERATION, ANGULAR_ACCELERATION, 100.);
        self.acceleration = Vec3::ZERO;
        if let Some(gust) = gust {
            let acceleration = gust.acceleration(self.position);
            self.acceleration = acceleration;
            // Body-frame moment per kg. Approximate I/m in m² for this frame.
            let moment = gust.offset.cross(self.rotation.inverse() * acceleration);
            // Controller roll, pitch and yaw correspond to Bevy -Z, X and -Y.
            angular += Vec3::new(-moment.z, moment.x, -moment.y) / Vec3::new(0.01, 0.01, 0.02);
        }
        self.rates += angular * DT;
        let omega = Vec3::new(self.rates.y, -self.rates.z, -self.rates.x);
        self.rotation = (self.rotation * Quat::from_scaled_axis(omega * DT)).normalize();
        self.acceleration += (self.rotation * Vec3::Y * collective - Vec3::Y) * GRAVITY;
        self.velocity += self.acceleration * DT;
        self.position += self.velocity * DT;
    }

    pub fn target(cue: Cue, slot: usize, tick: u64, count: usize) -> Self {
        let motion = Track {
            epoch: 0,
            staged: false,
            launch_inhibited: false,
            cue,
            slot,
            tick,
            count,
        }
        .target();
        Self {
            position: motion.metres(),
            velocity: motion.metres_per_second(),
            rotation: Quat::IDENTITY,
            rpm: if cue == Cue::Parked {
                [0.; 4]
            } else {
                [HOVER_RPM; 4]
            },
            acceleration: Vec3::ZERO,
            rates: Vec3::ZERO,
        }
    }
}

pub struct Fleet {
    /// Track used for the last flight interval. Its zero-based tick is the
    /// phase flown, before PlanCommit advances or switches to the next plan.
    pub tracks: [Option<Track>; COUNT],
    pub bodies: [Body; COUNT],
    pub lights: [Light; COUNT],
    pub controllers: Vec<Option<DroneRuntime>>,
    clock: RobotClockMock,
    pub tick: u64,
}

impl Fleet {
    pub fn new(
        clock: RobotClock,
        mock: RobotClockMock,
        #[cfg(not(target_arch = "wasm32"))] session: &zenoh::Session,
        seed: u64,
        recording: Option<&std::path::Path>,
    ) -> CuResult<Self> {
        let config = read_configuration_str(Controller::original_config(), None)?;
        let mut fleet = Self {
            lights: [Light::default(); COUNT],
            clock: mock,
            tick: 0,
            tracks: std::array::from_fn(|id| Some(Track::opening(id))),
            bodies: std::array::from_fn(|id| Body::target(Cue::default(), id, 0, COUNT)),
            controllers: (0..COUNT)
                .map(|id| {
                    controller(
                        id,
                        seed,
                        config.clone(),
                        clock.clone(),
                        #[cfg(not(target_arch = "wasm32"))]
                        session,
                        recording,
                    )
                    .map(Some)
                })
                .collect::<CuResult<_>>()?,
        };
        // Start all participants before waiting so even a single worker can start
        // the fleet. Each controller needs a baseline to see first-tick losses.
        let deadline = Instant::now() + Duration::from_secs(3);
        let time = fleet.clock.now();
        #[cfg(not(target_arch = "wasm32"))]
        let controllers = fleet.controllers.par_iter_mut();
        #[cfg(target_arch = "wasm32")]
        let controllers = fleet.controllers.iter_mut();
        controllers
            .zip(&fleet.bodies)
            .zip(&mut fleet.lights)
            .try_for_each(|((drone, &body), light)| -> CuResult<()> {
                *light = drone
                    .as_mut()
                    .expect("new controller")
                    .discover_roster(body, time, deadline)?;
                Ok(())
            })?;
        Ok(fleet)
    }

    #[cfg(test)]
    pub fn launch_permitted(&self) -> bool {
        self.controllers
            .iter()
            .flatten()
            .all(|d| d.interlock.permitted)
    }

    #[cfg(test)]
    pub fn load_test_tracks(&mut self) {
        for (drone, track) in self.controllers.iter_mut().zip(self.tracks) {
            if let Some(drone) = drone {
                drone.interlock.permitted = track.is_some_and(Track::armed);
                drone.test_commit = Some(crate::planning::PlanCommit::starting_at(track));
            }
        }
    }

    pub fn inject_failure(&mut self, mask: crate::radio::Mask, show: &mut crate::Show) {
        for (id, drone) in self.controllers.iter_mut().enumerate() {
            if crate::radio::contains(&mask, id) && drone.take().is_some() {
                // The controller and its bridge are gone. Mark the falling
                // airframe in red only in the preview.
                #[cfg(target_arch = "wasm32")]
                crate::bus::depart(id);
                self.lights[id] = Light::FAILURE;
                self.bodies[id].rpm = [0.; 4];
                self.tracks[id] = None;
                show.live -= 1;
            }
        }
    }

    #[cfg(test)]
    pub fn refresh_lights(&mut self) -> CuResult<()> {
        let time = self.clock.now();
        self.controllers
            .par_iter_mut()
            .zip(&mut self.lights)
            .enumerate()
            .try_for_each(|(id, (controller, light))| -> CuResult<()> {
                if let Some(controller) = controller {
                    *light = run_drone_iteration(
                        controller,
                        Sample {
                            body: self.bodies[id],
                            time,
                        },
                        Iteration::Refresh(self.tracks[id]),
                    )?
                    .1;
                }
                Ok(())
            })
    }

    pub fn step(&mut self, gust: Option<Gust>) -> CuResult<f32> {
        // Copper time continues across cue restarts.
        self.tick += 1;
        self.clock
            .set_value(self.tick * 1_000_000_000 / u64::from(HZ));
        let time = self.clock.now();
        #[cfg(not(target_arch = "wasm32"))]
        let controllers = self.controllers.par_iter_mut();
        #[cfg(target_arch = "wasm32")]
        let controllers = self.controllers.iter_mut();
        let errors = controllers
            .zip(&mut self.bodies)
            .zip(&mut self.lights)
            .zip(&mut self.tracks)
            .map(|(((controller, body), light), mirror)| -> CuResult<f32> {
                let Some(controller) = controller else {
                    return Ok(0.);
                };
                *mirror = None;
                let (rpm, lamp) = run_drone_iteration(
                    controller,
                    Sample { body: *body, time },
                    Iteration::Flight(mirror),
                )?;
                *light = lamp;
                let track = mirror.ok_or_else(|| CuError::from("Missing live drone track"))?;
                let next_position = track.cue.sample(track.slot, track.tick + 1, track.count);

                // An unpowered airframe still falls until it reaches the floor.
                if rpm.is_some() || body.position.y > crate::formation::PAD_Y {
                    body.integrate(rpm.unwrap_or_default(), gust);
                    if body.position.y < crate::formation::PAD_Y {
                        body.position.y = crate::formation::PAD_Y;
                        body.velocity.y = body.velocity.y.max(0.);
                    }
                }
                if rpm.is_none() {
                    body.rpm = [0.; 4];
                    // Static ground support preserves the actual contact pose.
                    if body.position.y <= crate::formation::PAD_Y {
                        body.velocity = Vec3::ZERO;
                        body.acceleration = Vec3::ZERO;
                        body.rates = Vec3::ZERO;
                    }
                    if track.cue == Cue::Cube {
                        return Ok(f32::INFINITY);
                    }
                    return Ok(0.);
                }
                let error = crate::formation::point(body.position)
                    .distance(next_position)
                    .get::<meter>();
                Ok(error)
            });
        #[cfg(not(target_arch = "wasm32"))]
        {
            errors.try_reduce(|| 0., |a, b| Ok(a.max(b)))
        }
        #[cfg(target_arch = "wasm32")]
        {
            errors.into_iter().try_fold(0_f32, |a, b| Ok(a.max(b?)))
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::flight::navigation;

    #[test]
    fn bdshot_requires_a_complete_frame_and_maps_each_esc_to_its_hub() {
        let mut frame = [100, 200, 300, 400].map(Some);
        let [fl, rl, fr, rr] = rotor_rpm(frame).unwrap();
        assert!(fl > rl && rl > fr && fr > rr);
        frame[2] = None;
        assert!(rotor_rpm(frame).is_none());
    }

    #[test]
    fn delayed_radio_preserves_provenance_on_a_quiet_tick() {
        let mut batch = CuRxBatch::<u32, 2>::default();
        let mut sample = CuMsg::new(Some(7));
        let origin = CuMsgOrigin {
            subsystem_code: 3,
            instance_id: 5,
            cl_id: 123,
        };
        sample.metadata.set_origin(origin.clone());
        let tov = Tov::Time(CuTime::from_nanos(777));
        sample.tov = tov;
        batch.0.push(sample);
        let mut dropped = CuMsg::new(Some(8));
        dropped.metadata.set_origin(origin.clone());
        batch.0.push(dropped);
        let mut msg = CuMsg::new(Some(batch));
        let mut queue = Vec::new();
        radio_delay(&mut msg, &mut queue, 10, |sender, value| {
            assert_eq!(sender, 5);
            (*value == 7).then_some(12)
        });
        assert!(msg.payload().is_none());
        radio_delay(&mut msg, &mut queue, 12, |_, _| unreachable!());
        let samples = &msg.payload().unwrap().0;
        assert_eq!(samples.len(), 1);
        assert_eq!(samples[0].metadata.origin, Some(origin));
        assert_eq!(samples[0].tov, tov);
        assert_eq!(samples[0].payload(), Some(&7));
        assert!(queue.is_empty());
    }

    #[test]
    fn simulated_permission_requires_a_new_staged_launch_from_parked() {
        let mut gate = Interlock::default();
        let mut track = Track {
            epoch: 2,
            ..Track::opening(0)
        };
        gate.observe(Some(&track));
        let launch = Track {
            cue: Cue::Cube,
            staged: true,
            ..track
        };
        gate.observe(Some(&launch));
        assert!(!gate.permitted);
        gate.observe(Some(&track));
        gate.observe(Some(&Track { epoch: 3, ..launch }));
        assert!(gate.permitted);
        track.epoch = 4;
        gate.observe(Some(&track));
        assert!(!gate.permitted);
    }

    #[test]
    fn touchdown_requires_current_navigation_samples() {
        let (clock, mock) = RobotClock::mock();
        mock.set_value(10_000_000);
        let ctx = CuContext::from_runtime_metadata(clock, 0, 0, 0, &[]);
        let sample = Sample {
            body: Body::target(Cue::Landing, 0, 0, COUNT),
            time: ctx.now(),
        };

        let initial = Some(Track {
            cue: Cue::Landing,
            ..Track::opening(0)
        });
        let mut task = crate::planning::PlanCommit::starting_at(initial);
        let mut baro = CuMsg::new(Some(sample.barometer()));
        let mut gnss = CuMsg::new(Some(sample.fix()));
        let now = Tov::Time(sample.time);
        let other = Tov::Time(CuTime::from_millis(1));

        for (pressure_time, fix_time, valid, expected) in [
            (other, now, true, Cue::Landing),
            (now, other, true, Cue::Landing),
            (now, now, false, Cue::Landing),
            (now, now, true, Cue::Parked),
        ] {
            baro.tov = pressure_time;
            gnss.tov = fix_time;
            gnss.payload_mut().as_mut().unwrap().gnss_fix_ok = valid;
            let mut out = (CuMsg::default(), CuMsg::default());
            task.process(
                &ctx,
                &(
                    &CuMsg::default(),
                    &CuMsg::default(),
                    &CuMsg::default(),
                    &baro,
                    &gnss,
                ),
                &mut out,
            )
            .unwrap();
            assert_eq!(out.0.payload().unwrap().unwrap().cue, expected);
        }
    }

    #[test]
    fn touchdown_preserves_the_measured_offset_and_attitude() {
        let mut fleet = crate::tests::test_fleet();
        fleet.tracks[0].as_mut().unwrap().cue = Cue::Landing;
        fleet.load_test_tracks();
        let mut body = Body::target(Cue::Landing, 0, 0, COUNT);
        body.position.x += 0.04;
        body.rotation = Quat::from_rotation_x(0.01);
        fleet.bodies[0] = body;
        fleet.step(None).unwrap();
        assert_eq!(fleet.tracks[0].unwrap().cue, Cue::Parked);
        assert_eq!(fleet.bodies[0].rpm, [0.; 4]);
        assert_eq!(fleet.bodies[0].position, body.position);
        assert_eq!(fleet.bodies[0].rotation, body.rotation);
        assert!(!fleet.controllers[0].as_ref().unwrap().interlock.permitted);
    }

    #[test]
    fn an_enabled_drone_without_permission_keeps_its_motors_off() {
        let mut fleet = crate::tests::test_fleet();
        fleet.controllers[0].as_mut().unwrap().interlock.permitted = false;
        fleet.step(None).unwrap();
        assert_eq!(fleet.bodies[0].rpm, [0.; 4]);
        assert_ne!(fleet.bodies[1].rpm, [0.; 4]);
    }

    #[test]
    fn first_motion_broadcast_uses_navigation_and_independent_link_delay() {
        let mut fleet = crate::tests::test_fleet();
        let start = fleet.bodies[0];
        fleet.step(None).unwrap();
        fleet.refresh_lights().unwrap();
        let mut delivered = 0;
        for (id, drone) in fleet.controllers.iter_mut().enumerate() {
            let received = drone
                .as_ref()
                .unwrap()
                .pending_motion
                .iter()
                .find_map(|(due, msg)| {
                    let obs = msg.payload()?;
                    (msg.metadata.origin.as_ref()?.instance_id == 0).then_some((due, obs))
                });
            if id != 0
                && let Some(delay) = crate::epoch::delay(42, 1, 0, 0, id)
            {
                let (due, obs) = received.unwrap();
                assert_eq!((*due, obs.tick), (1 + delay, 1));
                assert!(start.position.distance(obs.motion.metres()) < 0.001);
                assert_eq!(start.velocity, obs.motion.metres_per_second());
                delivered += 1;
            } else {
                assert!(received.is_none());
            }
        }
        assert!((1..COUNT - 1).contains(&delivered));
    }

    #[test]
    fn sim_sensors_preserve_position_velocity_and_body_axes() {
        let mut body = Body::target(Cue::Helix, 0, 0, COUNT);
        body.position = Vec3::new(-22., 8., 4.);
        body.velocity = Vec3::new(2., -1., 3.);
        body.rotation = Quat::from_rotation_y(std::f32::consts::FRAC_PI_2);
        body.rates = Vec3::new(0.1, -0.2, 0.3);
        let sample = Sample {
            body,
            time: CuTime::from(123_u64),
        };
        let motion = navigation(sample.fix(), sample.barometer());
        assert!(body.position.distance(motion.metres()) < 0.001);
        assert_eq!(motion.metres_per_second(), body.velocity);
        let imu = sample.imu();
        assert_eq!(imu.gyro_z.value, body.rates.z);
        assert!((imu.accel_z.value - GRAVITY).abs() < 1e-5);
        let mag = sample.magnetometer();
        assert!(mag.mag_x.value.abs() < 1e-10);
        assert!((mag.mag_y.value + 20e-6).abs() < 1e-10);
    }

    #[test]
    fn gyro_feedback_opposes_roll_after_a_lamp_refresh() {
        let mut fleet = crate::tests::test_fleet();

        // Use the constant-radius helix so the reference drone has negligible roll.
        for (id, track) in fleet.tracks.iter_mut().enumerate() {
            track.as_mut().unwrap().cue = Cue::Helix;
            fleet.bodies[id] = Body::target(Cue::Helix, id, 0, COUNT);
        }

        fleet.load_test_tracks();
        // Prime both PID stages, then disturb one drone without changing its pose.
        fleet.step(None).unwrap();
        fleet.bodies[0].rates.x = 1.;
        fleet.refresh_lights().unwrap();
        fleet.step(None).unwrap();
        let body = fleet.bodies[0];
        let [fl, rl, fr, rr] = body.rpm;
        assert!(fr > fl && rr > rl);
        assert!(body.rates.x.abs() < 0.25);
        assert!(fleet.bodies[1].rates.x.abs() < 0.01);
    }
}

#[cfg(all(test, feature = "record"))]
mod recording;
