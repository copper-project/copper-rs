//! Per-drone Copper tasks. Guidance only sees the local track, peer
//! observations, navigation sensors and attitude estimate.
use crate::consensus::Ballot;
use crate::formation::{COUNT, Cue};
use cu_gnss_payloads::GnssFixSolution;
use cu_sensor_payloads::BarometerPayload;
use cu_spatial_payloads::Point3f;
use cu29::units::si::{angle::radian, f32::Ratio, pressure::pascal, ratio::ratio};
use cu29::units::si::{f32::Velocity, length::meter, velocity::meter_per_second};
use cu29::{bincode, prelude::*};
use dodgy_3d::{Agent, AvoidanceOptions};
use fc::{AhrsPose, ControlInputs, FlightMode};
use glam::{Quat, Vec3};
use std::borrow::Cow;

pub const HZ: u32 = 120;
pub(crate) const DT: f32 = 1. / HZ as f32;
pub(crate) const GRAVITY: f32 = 9.81;
pub(crate) const HOVER_DRIVE: f32 = 0.5;
pub(crate) const RADIUS: f32 = 0.50;
pub(crate) const SPEED: f32 = 7.;
pub(crate) const HORIZON: f32 = 0.55;
pub(crate) const MAX_MARGIN: f32 = 0.65;

/// Local east, up, south coordinates for guidance and peer observations.
#[derive(
    Default,
    Debug,
    Clone,
    Copy,
    PartialEq,
    Reflect,
    serde::Serialize,
    serde::Deserialize,
    bincode::Encode,
    bincode::Decode,
)]
#[bincode(crate = "cu29::bincode")]
pub struct Motion {
    pub position: Point3f,
    pub velocity: [Velocity; 3],
}

impl Motion {
    pub fn new(position: Vec3, velocity: Vec3) -> Self {
        Self {
            position: crate::formation::point(position),
            velocity: velocity.to_array().map(Velocity::new::<meter_per_second>),
        }
    }

    pub fn metres(self) -> Vec3 {
        let p = self.position;
        Vec3::new(p.x.get::<meter>(), p.y.get::<meter>(), p.z.get::<meter>())
    }

    pub fn metres_per_second(self) -> Vec3 {
        self.velocity.map(|v| v.get::<meter_per_second>()).into()
    }

    pub fn is_finite(self) -> bool {
        self.metres().is_finite() && self.metres_per_second().is_finite()
    }
}

/// One drone’s committed slot and animation phase.
#[derive(
    Clone,
    Copy,
    Debug,
    serde::Serialize,
    serde::Deserialize,
    bincode::Encode,
    bincode::Decode,
    Reflect,
)]
#[bincode(crate = "cu29::bincode")]
pub struct Track {
    pub epoch: u64,
    pub cue: Cue,
    pub slot: usize,
    pub count: usize,
    pub tick: u64,
    pub staged: bool,
    pub launch_inhibited: bool,
}

impl Track {
    fn light_tick(self) -> u64 {
        (self.slot / crate::formation::LAYER) as u64 * u64::from(HZ)
    }

    pub fn launching(self) -> bool {
        self.staged && self.tick <= crate::formation::LAYERS as u64 * u64::from(HZ)
    }

    pub fn armed(self) -> bool {
        !self.launch_inhibited
            && self.cue != Cue::Parked
            && (!self.staged || self.tick >= self.light_tick() + u64::from(HZ))
    }

    pub(crate) fn at_rest_on_pad(self, motion: Motion) -> bool {
        let offset = motion.metres() - self.target().metres();
        let velocity = motion.metres_per_second();
        // Allow for pressure quantization at pad height. A slow final
        // approach still has vertical speed until the ground supports us.
        offset.y.abs() < 0.001
            && offset.length() < 0.08
            && velocity.y.abs() < 0.01
            && velocity.length() < 0.2
    }

    pub(crate) fn target(self) -> Motion {
        let position = self.cue.sample(self.slot, self.tick, self.count);
        let next = self.cue.sample(self.slot, self.tick + 1, self.count);
        Motion {
            position,
            velocity: [
                next.x - position.x,
                next.y - position.y,
                next.z - position.z,
            ]
            .map(|delta| Velocity::new::<meter_per_second>(delta.get::<meter>() * HZ as f32)),
        }
    }

    pub fn opening(id: usize) -> Self {
        Self {
            epoch: 0,
            cue: Cue::default(),
            slot: id,
            count: COUNT,
            tick: 0,
            staged: false,
            launch_inhibited: false,
        }
    }
}

pub type ActiveTrack = Option<Track>;
pub type Traffic = Vec<Motion>;

/// A local permit is necessary, but the committed launch schedule still applies.
#[derive(Reflect)]
pub struct Arming;

impl Freezable for Arming {}

impl CuTask for Arming {
    type Resources<'r> = ();
    type Input<'m> = input_msg!('m, bool, ActiveTrack);
    type Output<'m> = CuMsg<bool>;

    fn new(_: Option<&ComponentConfig>, _: ()) -> CuResult<Self> {
        Ok(Self)
    }

    fn process(
        &mut self,
        _: &CuContext,
        (permission, active): &Self::Input<'_>,
        out: &mut Self::Output<'_>,
    ) -> CuResult<()> {
        out.set_payload(
            permission.payload() == Some(&true)
                && active
                    .payload()
                    .copied()
                    .flatten()
                    .is_some_and(Track::armed),
        );
        out.tov = permission.tov;
        Ok(())
    }
}

#[derive(
    Clone,
    Copy,
    Debug,
    Default,
    PartialEq,
    Reflect,
    serde::Serialize,
    serde::Deserialize,
    bincode::Encode,
    bincode::Decode,
)]
#[bincode(crate = "cu29::bincode")]
pub struct Light(pub [f32; 3]);

// Standard sRGB transfer for the artwork and the ground station's RGB bytes.
fn srgb_to_linear(channel: f32) -> f32 {
    if channel <= 0.04045 {
        channel / 12.92
    } else {
        ((channel + 0.055) / 1.055).powf(2.4)
    }
}

fn linear_to_srgb(channel: f32) -> f32 {
    if channel <= 0.0031308 {
        12.92 * channel
    } else {
        1.055 * channel.powf(1. / 2.4) - 0.055
    }
}

impl Light {
    pub const VIOLET: Self = Self([8., 0.15, 21.]);
    pub const LIME: Self = Self([3.4, 10., 0.06]);
    pub const ELECTION: Self = Self([0.04, 2.5, 24.]);
    pub const LAUNCH_VOTE: Self = Self([18., 0.12, 5.]);
    pub const LEADER: Self = Self([16., 15., 0.04]);
    pub const WHITE: Self = Self([3., 3., 3.4]);
    pub const FAILURE: Self = Self([36., 0., 0.]);

    pub fn srgb(self) -> [u8; 3] {
        let peak = self.0.into_iter().fold(3.4, f32::max);
        self.0
            .map(|v| (linear_to_srgb(v / peak) * 255.).round() as u8)
    }
}

#[derive(Reflect, Default, bincode::Encode, bincode::Decode)]
#[bincode(crate = "cu29::bincode")]
pub struct Lighting {
    current: Light,
    target: Light,
    remaining: u32,
    armed: bool,
    blink_start: Option<u64>,
    vote_ticks: u32,
    ballot: Ballot,
}

impl Freezable for Lighting {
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

impl Lighting {
    fn fade(&mut self, target: Light) -> Light {
        if self.target != target {
            self.remaining = if self.target == Light::default() || target == Light::FAILURE {
                1
            } else {
                HZ
            };
            self.target = target;
        }
        if self.remaining == 1 {
            self.current = target;
            self.remaining = 0;
        } else if self.remaining > 1 {
            for (v, end) in self.current.0.iter_mut().zip(target.0) {
                *v += (end - *v) / self.remaining as f32;
            }
            self.remaining -= 1;
        }
        self.current
    }
}
impl CuTask for Lighting {
    type Resources<'r> = ();
    type Input<'m> = input_msg!('m, ActiveTrack, bool, crate::consensus::Leadership, Ballot);
    type Output<'m> = output_msg!(Light);
    fn new(_: Option<&ComponentConfig>, _: ()) -> CuResult<Self> {
        Ok(Self::default())
    }
    fn process(
        &mut self,
        ctx: &CuContext,
        (active_track, arming, leadership, ballot): &Self::Input<'_>,
        output: &mut Self::Output<'_>,
    ) -> CuResult<()> {
        let assignment = active_track
            .payload()
            .ok_or_else(|| CuError::from("Missing assignment"))?;
        let now = ctx.now().as_nanos();
        let armed = arming.payload().copied().unwrap_or(false);
        if self.armed && !armed {
            self.blink_start = Some(now);
        }
        self.armed = armed;
        if armed || assignment.is_some_and(|t| t.cue == Cue::Cube) {
            self.blink_start = None;
        }
        if let Some(start) = self.blink_start {
            let elapsed = now.saturating_sub(start);
            if elapsed < 2_000_000_000 {
                let red = (elapsed / 250_000_000).is_multiple_of(2);
                output.set_payload(if red {
                    Light::FAILURE
                } else {
                    Light::default()
                });
                output.tov = active_track.tov;
                self.current = Light::default();
                self.target = Light::default();
                self.remaining = 0;
                return Ok(());
            }
            self.blink_start = None;
        }
        let leader = leadership.payload().and_then(|s| s.leader) == Some(ctx.instance_id() as u8);
        let opening = assignment
            .is_some_and(|t| t.cue == Cue::Cube || (t.cue == Cue::Parked && t.epoch == 0));
        let mut light = self.fade(match assignment.map(|t| (t.cue, t.slot, t.count)) {
            None => Light::FAILURE,
            Some((Cue::Parked, ..)) => Light::default(),
            Some((Cue::Cube, ..))
                if assignment.is_some_and(|t| t.staged && t.tick < t.light_tick()) =>
            {
                Light::default()
            }
            Some((Cue::Cube | Cue::Landing, ..)) => Light::WHITE,
            Some((Cue::Cheetah, slot, _)) => Light(
                crate::formation::cheetah_color(slot)
                    .map(|v| 3.4 * srgb_to_linear(v as f32 / 255.)),
            ),
            Some((_, slot, count)) if slot >= Cue::strands(count) => Light::WHITE,
            Some((_, slot, _)) if slot.is_multiple_of(2) => Light::VIOLET,
            Some(_) => Light::LIME,
        });
        // A ballot can last one tick. Let its flash decay over the underlying
        // cue without changing the layer schedule or the next cue's fade.
        const FLASH: u32 = HZ * 3 / 4;
        if !opening || leader {
            self.vote_ticks = 0;
        } else if let Some(&ballot) = ballot.payload() {
            self.ballot = ballot;
            self.vote_ticks = FLASH;
        }
        if opening && leader {
            light = Light::LEADER;
        } else if self.vote_ticks > 0 {
            let flash = match self.ballot {
                Ballot::Election => Light::ELECTION,
                Ballot::Launch => Light::LAUNCH_VOTE,
            };
            let mix = (2. * self.vote_ticks as f32 / FLASH as f32).min(1.);
            light = Light(Vec3::from(light.0).lerp(flash.0.into(), mix).to_array());
            self.vote_ticks -= 1;
        }
        output.set_payload(light);
        output.tov = active_track.tov;
        Ok(())
    }
}

#[derive(Reflect)]
pub struct Guidance;
impl Freezable for Guidance {}

fn agent(motion: Motion) -> Agent {
    Agent {
        position: motion.metres().to_array().into(),
        velocity: motion.metres_per_second().to_array().into(),
        radius: RADIUS,
        avoidance_responsibility: 1.,
    }
}

impl CuTask for Guidance {
    type Resources<'r> = ();
    type Input<'m> =
        input_msg!('m, ActiveTrack, BarometerPayload, GnssFixSolution, AhrsPose, bool, Traffic);
    type Output<'m> = output_msg!(ControlInputs);

    fn new(_: Option<&ComponentConfig>, _: ()) -> CuResult<Self> {
        Ok(Self)
    }

    fn process(
        &mut self,
        _: &CuContext,
        (active_track, barometer, gnss, attitude, arming, traffic): &Self::Input<'_>,
        output: &mut Self::Output<'_>,
    ) -> CuResult<()> {
        let armed = arming.payload().copied().unwrap_or(false);
        if !armed {
            output.set_payload(ControlInputs::default());
            output.tov = arming.tov;
            return Ok(());
        }
        let nearby = traffic
            .payload()
            .ok_or_else(|| CuError::from("Missing traffic"))?;
        let assignment = active_track
            .payload()
            .ok_or_else(|| CuError::from("Missing assignment"))?;
        let track = assignment.ok_or_else(|| CuError::from("No active track"))?;
        let barometer = barometer
            .payload()
            .ok_or_else(|| CuError::from("Missing altitude"))?;
        let fix = gnss
            .payload()
            .filter(|fix| fix.gnss_fix_ok)
            .ok_or_else(|| CuError::from("Missing GNSS fix"))?;
        let pose = attitude
            .payload()
            .ok_or_else(|| CuError::from("Missing attitude"))?;
        let me = agent(navigation(*fix, *barometer));
        let goal = agent(track.target());
        let mut preferred = goal.velocity
            + 2. * (goal.position - me.position)
            + 0.2 * (goal.velocity - me.velocity);
        if track.cue == Cue::Landing {
            // Slow the final approach before nearby parked airframes enter the avoidance horizon.
            let height = (me.position.y - goal.position.y).max(0.);
            // Maintain a gentle descent through the last few centimetres
            // instead of converging asymptotically just above the pad.
            preferred.y = preferred.y.clamp(-1. - 0.55 * height, -0.1);
        }
        let distance = (goal.position - me.position).length();
        let neighbors: Vec<_> = nearby
            .iter()
            .map(|&m| {
                let mut peer = agent(m);
                // Keep the margin through crossing maneuvers, even as radial
                // closing speed falls to zero at the point of closest approach.
                let relative = me.velocity - peer.velocity;
                let closing = relative.dot((peer.position - me.position).normalize_or_zero());
                // Near the target, allow lateral motion within a formation.
                let crossing = relative.length() * distance.min(1.);
                peer.radius += (closing.max(crossing) * 0.1).min(MAX_MARGIN);
                Cow::Owned(peer)
            })
            .collect();
        let safe = me.compute_avoiding_velocity(
            &neighbors,
            preferred,
            SPEED,
            DT,
            &AvoidanceOptions {
                time_horizon: HORIZON,
            },
        );
        let mut acceleration = ((safe - me.velocity) / 0.1).clamp_length_max(9.);
        // Keep enough thrust for attitude control when reversing an ascent.
        if track.cue == Cue::Landing {
            acceleration.y = acceleration.y.max(-5.);
        }
        // With the nose along -Z, positive roll tilts right and pitch tilts aft.
        let thrust = Vec3::from_array(acceleration.to_array()) + GRAVITY * Vec3::Y;
        let axis = Quat::from_rotation_y(pose.yaw.get::<radian>()) * thrust.normalize();
        // Match the angle-mode stick range in copperconfig.ron.
        let limit = 75_f32.to_radians();
        let collective = HOVER_DRIVE * thrust.length() / GRAVITY;
        // Invert QuadXMixer’s low-throttle blend with zero idle.
        let throttle = if collective < 0.5 {
            (0.5 * collective).sqrt()
        } else {
            collective
        };
        output.set_payload(ControlInputs {
            roll: Ratio::new::<ratio>(axis.x.asin() / limit),
            pitch: Ratio::new::<ratio>(axis.z.atan2(axis.y) / limit),
            mode: FlightMode::Angle,
            throttle: Ratio::new::<ratio>(throttle),
            armed,
            ..Default::default()
        });
        output.tov = active_track.tov;
        Ok(())
    }
}

// Local tangent plane at the show’s GNSS origin. Local +Z is south.
pub(crate) const LAT: f64 = 30.389861114639405;
pub(crate) const LON: f64 = -97.69316827380047;
pub(crate) const NORTH_SCALE: f64 = 111_320.;
pub(crate) fn east_scale() -> f64 {
    NORTH_SCALE * LAT.to_radians().cos()
}

pub(crate) fn navigation(fix: GnssFixSolution, barometer: BarometerPayload) -> Motion {
    let east = (fix.position.longitude_degrees() - LON) * east_scale();
    let north = (fix.position.latitude_degrees() - LAT) * NORTH_SCALE;
    let pressure = f64::from(barometer.pressure.get::<pascal>());
    let altitude = 44_330. * (1. - (pressure / 101_325.).powf(1. / 5.255));
    Motion {
        position: Point3f::from_meters(east as f32, altitude as f32, -north as f32),
        velocity: [fix.velocity_east, -fix.velocity_down, -fix.velocity_north],
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn touchdown_requires_pad_height_alignment_and_low_speed() {
        let track = Track {
            cue: Cue::Landing,
            ..Track::opening(0)
        };
        let pad = track.target().metres();
        let settled = |offset, velocity| track.at_rest_on_pad(Motion::new(pad + offset, velocity));
        assert!(settled(Vec3::ZERO, Vec3::ZERO));
        assert!(!settled(Vec3::Y * 0.04, Vec3::ZERO));
        assert!(!settled(Vec3::X * 0.12, Vec3::ZERO));
        assert!(!settled(Vec3::ZERO, -Vec3::Y * 0.1));
        assert!(!settled(Vec3::ZERO, Vec3::X * 0.3));
    }

    #[test]
    fn returning_to_cube_does_not_restart_layer_launch() {
        let mut track = Track::opening(COUNT - 1);
        track.cue = Cue::Cube;
        let mut output = CuMsg::default();
        let mut armed = |track, permit| {
            Arming
                .process(
                    &CuContext::new_with_clock(),
                    &(&CuMsg::new(permit), &CuMsg::new(Some(Some(track)))),
                    &mut output,
                )
                .unwrap();
            output.payload() == Some(&true)
        };
        assert!(armed(track, Some(true)));
        assert!(!armed(track, None));
        track.staged = true;
        assert!(!armed(track, Some(true)));
        track.tick = track.light_tick() + u64::from(HZ);
        assert!(armed(track, Some(true)));
        track.launch_inhibited = true;
        assert!(!armed(track, Some(true)));
    }

    #[test]
    fn guidance_defaults_to_disarmed_without_local_permission() {
        let mut output = CuMsg::default();
        Guidance
            .process(
                &CuContext::new_with_clock(),
                &(
                    &CuMsg::default(),
                    &CuMsg::default(),
                    &CuMsg::default(),
                    &CuMsg::default(),
                    &CuMsg::default(),
                    &CuMsg::default(),
                ),
                &mut output,
            )
            .unwrap();
        assert!(!output.payload().unwrap().armed);
    }

    #[test]
    fn retargeting_an_unfinished_fade_starts_at_the_current_color() {
        let mut lamp = Lighting::default();
        assert_eq!(lamp.fade(Light::VIOLET), Light::VIOLET);
        for _ in 0..HZ / 2 {
            lamp.fade(Light::LIME);
        }
        let mid = Vec3::from(lamp.current.0);
        assert!(mid.distance(Vec3::from(Light::VIOLET.0).lerp(Light::LIME.0.into(), 0.5)) < 0.001);
        let next = Vec3::from(lamp.fade(Light::WHITE).0);
        assert!(next.distance(mid.lerp(Light::WHITE.0.into(), DT)) < 0.001);
        for _ in 1..HZ {
            lamp.fade(Light::WHITE);
        }
        assert_eq!(lamp.current, Light::WHITE);
        assert_eq!(lamp.fade(Light::FAILURE), Light::FAILURE);
    }
}
