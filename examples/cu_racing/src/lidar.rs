//! Simulate a 40 Hz Hokuyo scan from chassis poses sampled at the physics rate.
use crate::sensors::TICK_US;
use avian3d::prelude::{LayerMask, SpatialQuery, SpatialQueryFilter};
use bevy::prelude::{Dir3, Quat, Vec3};
use cu_hokuyo::{BEAMS, Scan, bearing};
use cu29::prelude::*;

pub(crate) const SCAN_PERIOD_US: u64 = 25_000;
pub(crate) const SWEEP_US: u64 = SCAN_PERIOD_US * 3 / 4;
// The oldest beam needs a pair of poses for interpolation, including scan delivery lag.
const HISTORY: usize = SWEEP_US.div_ceil(TICK_US) as usize + 2;

pub(crate) fn scan_time(now: CuTime) -> Tov {
    let end = CuTime::from_micros(now.as_micros() / SCAN_PERIOD_US * SCAN_PERIOD_US);
    Tov::Range(CuTimeRange {
        start: end - CuDuration::from_micros(SWEEP_US),
        end,
    })
}

pub(crate) const LASER_OFFSET: Vec3 = Vec3::new(0., 0.13, -0.12);

#[derive(Default, Clone, serde::Serialize, serde::Deserialize)]
pub(crate) struct SimLaser {
    poses: [(Vec3, Quat); HISTORY],
    elapsed: u64,
}

impl SimLaser {
    pub(crate) fn lag(&self) -> u64 {
        self.elapsed % SCAN_PERIOD_US
    }

    pub(crate) fn sample(
        &mut self,
        spatial: &SpatialQuery,
        p: Vec3,
        q: Quat,
        mask: LayerMask,
    ) -> Option<Scan> {
        self.poses.rotate_right(1);
        self.poses[0] = (p, q);
        self.elapsed += TICK_US;
        let lag = self.lag();
        (lag < TICK_US).then(|| {
            let filter = SpatialQueryFilter::from_mask(mask);
            let ranges_mm = (0..BEAMS)
                .map(|i| {
                    // Interpolate chassis pose at emission during the 270° sweep.
                    let age = (lag as f32
                        + (BEAMS - 1 - i) as f32 * (SWEEP_US as f32 / (BEAMS - 1) as f32))
                        / TICK_US as f32;
                    let k = age as usize;
                    let (a, b) = (self.poses[k], self.poses[k + 1]);
                    let rot = a.1.slerp(b.1, age.fract());
                    let origin = a.0.lerp(b.0, age.fract()) + rot * LASER_OFFSET;
                    let dir = rot * Quat::from_rotation_y(bearing(i)) * Vec3::NEG_Z;
                    spatial
                        .cast_ray(origin, Dir3::new_unchecked(dir), 10., true, &filter)
                        .filter(|hit| hit.distance >= 0.06)
                        .map_or(0, |hit| (hit.distance * 1000.).round() as u16)
                })
                .collect();
            Scan { ranges_mm }
        })
    }
}
