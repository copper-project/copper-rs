//! Localized gusts on the fixed flight clock.
use crate::{flight::HZ, sim::Fleet};
use glam::Vec3;
use rand::{RngExt, rngs::SmallRng, seq::IteratorRandom};

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum Level {
    #[default]
    Off,
    Light,
    Medium,
    Strong,
}

#[derive(Default)]
pub struct Wind {
    pub level: Level,
    pulse: Option<Pulse>,
    wait: u32,
}

struct Pulse {
    origin: Vec3,
    direction: Vec3,
    offset: Vec3,
    width: f32,
    duration: u32,
    age: u32,
}

/// A snapshot shared by all drones for one physics step.
#[derive(Clone, Copy)]
pub struct Gust {
    center: Vec3,
    width: f32,
    peak: Vec3,
    // Center of pressure relative to the center of mass in body metres.
    pub offset: Vec3,
}

impl Gust {
    pub fn acceleration(self, position: Vec3) -> Vec3 {
        let distance = position.distance_squared(self.center);
        self.peak * (-0.5 * distance / self.width.powi(2)).exp()
    }
}

impl Wind {
    pub fn cycle(&mut self) {
        self.level = match self.level {
            Level::Off => Level::Light,
            Level::Light => Level::Medium,
            Level::Medium => Level::Strong,
            Level::Strong => Level::Off,
        };
        if self.level == Level::Off {
            *self = Self::default();
        }
    }

    pub fn advance(&mut self, fleet: &Fleet) -> Option<Gust> {
        // Peak external acceleration in m/s².
        let strength = match self.level {
            Level::Off => return None,
            Level::Light => 1.5,
            Level::Medium => 3.5,
            Level::Strong => 7.,
        };
        if self.pulse.is_none() && self.wait > 0 {
            self.wait -= 1;
            return None;
        }
        if self.pulse.is_none() {
            #[cfg(target_arch = "wasm32")]
            let mut rng = <SmallRng as rand::SeedableRng>::seed_from_u64(fleet.tick);
            #[cfg(not(target_arch = "wasm32"))]
            let mut rng: SmallRng = rand::make_rng();
            let (id, _) = fleet
                .tracks
                .iter()
                .enumerate()
                .filter(|(_, track)| track.is_some())
                .choose(&mut rng)?;
            let (x, z) = rng.random_range(0.0..std::f32::consts::TAU).sin_cos();
            self.pulse = Some(Pulse {
                origin: fleet.bodies[id].position,
                direction: Vec3::new(x, rng.random_range(-0.18..0.18), z).normalize(),
                offset: Vec3::new(
                    rng.random_range(-0.02..0.02),
                    0.025,
                    rng.random_range(-0.02..0.02),
                ),
                width: rng.random_range(4.0..9.0),
                duration: rng.random_range(HZ..=3 * HZ),
                age: 0,
            });
            self.wait = rng.random_range(HZ..=4 * HZ);
        }
        let pulse = self.pulse.as_mut()?;
        pulse.age += 1;
        let phase = pulse.age as f32 / pulse.duration as f32;
        let gust = Gust {
            center: pulse.origin + pulse.direction * ((phase - 0.5) * 2. * pulse.width),
            width: pulse.width,
            offset: pulse.offset,
            peak: pulse.direction * strength * (std::f32::consts::PI * phase).sin().powi(2),
        };
        if pulse.age == pulse.duration {
            self.pulse = None;
        }
        Some(gust)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{Body, COUNT, Cue, tests::test_fleet};
    use glam::EulerRot;

    #[test]
    fn gusts_sweep_fade_and_stop_when_cycled_off() {
        let fleet = test_fleet();
        let mut wind = Wind::default();
        assert!(wind.advance(&fleet).is_none());
        wind.cycle();
        let first = wind.advance(&fleet).unwrap();
        let pulse = wind.pulse.as_ref().unwrap();
        let duration = pulse.duration;
        let origin = pulse.origin;
        let direction = pulse.direction;
        assert!(first.peak.length() < 0.01);
        assert!((first.center - origin).dot(direction) < 0.);
        for _ in 1..duration / 2 {
            wind.advance(&fleet);
        }
        let middle = wind.advance(&fleet).unwrap();
        assert!(middle.acceleration(origin).length() > 1.49);
        assert!(
            middle
                .acceleration(origin + Vec3::X * middle.width * 4.)
                .length()
                < 0.001
        );
        wind.cycle();
        assert!(wind.advance(&fleet).unwrap().peak.length() > 3.);
        wind.cycle();
        assert!(wind.advance(&fleet).unwrap().peak.length() > 6.);
        wind.cycle();
        assert!(wind.advance(&fleet).is_none());
        assert!(wind.pulse.is_none());
    }

    #[test]
    fn off_center_hit_moves_six_axes_and_recovers_without_heading_hold() {
        let mut fleet = test_fleet();
        for (id, track) in fleet.tracks.iter_mut().enumerate() {
            track.as_mut().unwrap().cue = Cue::Helix;
            fleet.bodies[id] = Body::target(Cue::Helix, id, 0, COUNT);
        }
        fleet.load_test_tracks();
        let body = fleet.bodies[0];
        let gust = Gust {
            center: body.position,
            width: 5.,
            peak: Vec3::new(5., 1., 4.),
            offset: Vec3::new(-0.015, 0.025, 0.015),
        };
        fleet.step(Some(gust)).unwrap();
        let hit = fleet.bodies[0];
        assert!((hit.velocity - body.velocity).abs().min_element() > 0.001);
        let (yaw, pitch, roll) = hit.rotation.to_euler(EulerRot::YXZ);
        assert!(Vec3::new(yaw, pitch, roll).abs().min_element() > 0.0001);
        for _ in 1..HZ {
            fleet.step(Some(gust)).unwrap();
        }
        assert!(fleet.bodies[0].rotation.to_euler(EulerRot::YXZ).0.abs() > 0.01);
        for _ in 0..3 * HZ {
            fleet.step(None).unwrap();
        }
        // Neutral yaw arrests spin while allowing a new heading.
        assert!(fleet.bodies[0].rotation.to_euler(EulerRot::YXZ).0.abs() > 0.01);
        assert!(
            fleet.bodies[0]
                .position
                .distance(Cue::Helix.position(0, u64::from(4 * HZ)))
                < 0.1
        );
    }
}
