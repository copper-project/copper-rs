//! Follow the measured racing line with pure pursuit.
use crate::car::Controls;
use crate::{
    mapping::localization::VehicleState, mapping::track_builder::CompletedTrack,
    racing_line::Reference,
};
use cu29::prelude::*;
use std::sync::Arc;

mod pursuit {
    use super::*;
    use bevy::math::{Vec3, Vec3Swizzles};

    #[derive(Default, Reflect, serde::Serialize, serde::Deserialize)]
    pub struct PurePursuit {
        #[reflect(ignore)]
        pub line: Option<Arc<Reference>>,
    }
    crate::state::freeze_state!(PurePursuit);
    impl PurePursuit {
        pub(super) fn command(&self, m: &VehicleState) -> Option<Controls> {
            let line = &self.line.as_deref()?.points;
            let speed = -(m.rotation.inverse() * m.velocity).z;
            let lookahead = (0.65 + 0.14 * speed).clamp(0.8, 1.6);
            let n = line.len();
            let target = (1..=30)
                .map(|i| line[(m.station + i) % n] - m.position)
                .find(|d| d.length() >= lookahead)?;
            let local = m.rotation.inverse() * target;
            if local.z >= 0. {
                return None;
            }
            let angle = (-2. * (crate::car::LF + crate::car::LR) * local.x)
                .atan2(local.xz().length_squared());
            let grade = (m.rotation * Vec3::NEG_Z).y;
            Some(Controls {
                steer: (angle / crate::car::STEERING_LOCK.raw()).clamp(-1., 1.),
                pedal: (0.55 * (4. - speed) + 0.04 + 0.65 * grade).clamp(-0.6, 0.45),
            })
        }
    }
}
pub use pursuit::PurePursuit;

impl CuTask for PurePursuit {
    type Resources<'r> = ();
    type Input<'m> = input_msg!('m, VehicleState, CompletedTrack);
    type Output<'m> = output_msg!(Controls);
    fn new(_: Option<&ComponentConfig>, _: ()) -> CuResult<Self> {
        Ok(Self::default())
    }
    fn process(
        &mut self,
        _: &CuContext,
        (pose, event): &Self::Input<'_>,
        out: &mut Self::Output<'_>,
    ) -> CuResult<()> {
        out.tov = pose.tov;
        if let Some(track) = event.payload() {
            self.line = track.line.clone();
        }
        *out.payload_mut() = pose
            .payload()
            .filter(|s| !s.lost())
            .and_then(|m| self.command(m));

        Ok(())
    }
}
