//! Preview targets in metres. Y is up, the audience looks down -Z.
use cu_spatial_payloads::Point3f;
use cu29::prelude::Reflect;
use glam::{Vec2, Vec3};
use std::f32::consts::{PI, TAU};

pub fn point(v: Vec3) -> Point3f {
    Point3f::from_meters(v.x, v.y, v.z)
}

pub const COUNT: usize = 200;
/// One rotation or cheetah stride takes 24 seconds.
pub const PERIOD: u64 = 24 * crate::flight::HZ as u64;
const FRAMES: usize = 60;
const FRAME_TICKS: u64 = PERIOD / FRAMES as u64;
const _: () = assert!(PERIOD.is_multiple_of(FRAMES as u64));

const HALF_LENGTH: f32 = 24.;
const HELIX_RADIUS: f32 = 8.;
const RADIUS: f32 = 12.0;

type LampTrack = ([u8; 3], f32, [[f32; 2]; FRAMES]);
static CHEETAH: [LampTrack; COUNT] = include!(concat!(env!("OUT_DIR"), "/cheetah.rs"));

pub fn cheetah_color(slot: usize) -> [u8; 3] {
    CHEETAH[slot].0
}

#[derive(
    Default,
    Clone,
    Copy,
    Debug,
    PartialEq,
    Eq,
    Reflect,
    serde::Serialize,
    serde::Deserialize,
    cu29::bincode::Encode,
    cu29::bincode::Decode,
)]
#[bincode(crate = "cu29::bincode")]
pub enum Cue {
    Cheetah,
    Helix,
    Sphere,
    #[default]
    Parked,
    Cube,
    Landing,
}

pub const PAD_Y: f32 = -22.;
pub const LAYER: usize = 40;
pub const LAYERS: usize = COUNT / LAYER;

impl Cue {
    pub fn accepts(self, next: Self) -> bool {
        match self {
            Self::Parked => next == Self::Cube,
            Self::Landing => false,
            _ => matches!(
                next,
                Self::Cube | Self::Cheetah | Self::Sphere | Self::Helix | Self::Landing
            ),
        }
    }

    pub fn strands(count: usize) -> usize {
        count - 4 * ((count + 10) / 20)
    }

    #[cfg(test)]
    pub fn position(self, id: usize, tick: u64) -> Vec3 {
        self.coordinates(id, tick, COUNT)
    }

    pub fn sample(self, id: usize, tick: u64, count: usize) -> Point3f {
        point(self.coordinates(id, tick, count))
    }

    fn coordinates(self, id: usize, tick: u64, count: usize) -> Vec3 {
        let phase = TAU * (tick % PERIOD) as f32 / PERIOD as f32;
        match self {
            Self::Cube | Self::Landing | Self::Parked => {
                // Five pads around each vertical column, top layer first.
                let layer = id / LAYER;
                let x = (id % 8) as f32 * 3. - 10.5;
                let z = ((id % LAYER) / 8) as f32 * 5.25 - 10.5;
                // A fixed angle keeps the five depth rows visible from the audience.
                let (x, z) = (0.96 * x + 0.28 * z, 0.96 * z - 0.28 * x);
                if self == Self::Cube {
                    Vec3::new(x, 10.5 - layer as f32 * 5.25, z)
                } else {
                    let (dx, dz) = (TAU * layer as f32 / LAYERS as f32).sin_cos();
                    Vec3::new(x + dx, PAD_Y, z + dz)
                }
            }
            Self::Cheetah => {
                let (_, z, frames) = &CHEETAH[id];
                // Start in full extension. A periodic cubic keeps target velocities continuous.
                let frame = ((tick % PERIOD) / FRAME_TICKS) as usize + 12;
                let t = (tick % FRAME_TICKS) as f32 / FRAME_TICKS as f32;
                let [a, b, c, d] = [frame - 1, frame, frame + 1, frame + 2]
                    .map(|i| Vec2::from(frames[i % frames.len()]));
                let p = b + 0.5
                    * t
                    * ((c - a) + t * ((2. * a - 5. * b + 4. * c - d) + t * (3. * (b - c) + d - a)));
                p.extend(*z)
            }
            Self::Helix => {
                let strands = Self::strands(count);
                let (u, radius) = if id < strands {
                    let len = (strands + 1 - id % 2) / 2;
                    let u = if len == 1 {
                        0.5
                    } else {
                        (id / 2) as f32 / (len - 1) as f32
                    };
                    (
                        u,
                        if id.is_multiple_of(2) {
                            HELIX_RADIUS
                        } else {
                            -HELIX_RADIUS
                        },
                    )
                } else {
                    let offset = id - strands;
                    let rungs = (count - strands) / 4;
                    // Preserve the original 200-light rung positions.
                    let u = (offset / 4 * 8 + 4) as f32 / (rungs * 8 - 1) as f32;
                    (u, (offset % 4) as f32 * 3.2 - 4.8)
                };
                let (sin, cos) = (phase + 2. * TAU * u).sin_cos();
                Vec3::new(HALF_LENGTH * (2. * u - 1.), radius * cos, radius * sin)
            }
            Self::Sphere => {
                let y = 1. - (2 * id + 1) as f32 / count as f32;
                let r = (1. - y * y).sqrt();
                let (sin, cos) = (phase + id as f32 * PI * (3. - 5_f32.sqrt())).sin_cos();
                RADIUS * Vec3::new(r * cos, y, r * sin)
            }
        }
    }

    /// Maximum projection onto an arbitrary (possibly non-unit) vector.
    pub fn extent(self, n: Vec3) -> f32 {
        match self {
            Self::Cube => Vec3::new(13.02, 10.5, 13.02).dot(n.abs()),
            Self::Landing | Self::Parked => Vec3::new(14.02, -PAD_Y, 14.02).dot(n.abs()),
            Self::Cheetah => Vec3::new(24., 13., 2.7).dot(n.abs()),
            Self::Helix => HALF_LENGTH * n.x.abs() + HELIX_RADIUS * n.y.hypot(n.z),
            Self::Sphere => RADIUS * n.length(),
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn cues_loop_and_keep_lights_separate() {
        for cue in [Cue::Cheetah, Cue::Helix, Cue::Sphere] {
            for i in 0..COUNT {
                let p = cue.position(i, 0);
                assert_eq!(p, cue.position(i, PERIOD));
                for j in 0..i {
                    assert!(p.distance(cue.position(j, 0)) > 1.);
                }
            }
        }
    }
}
