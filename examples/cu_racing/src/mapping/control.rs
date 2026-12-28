use super::{localization::VehicleState, track_builder::CompletedTrack};
use crate::car::Controls;
use cu29::prelude::*;

#[cfg(not(feature = "pursuit"))]
mod mpcc {
    use super::*;
    use crate::mapping::Road;
    use crate::optimizer::{Model, Optimizer};
    use bincode::{Decode, Encode};

    #[derive(Default, Reflect)]
    pub struct Mpcc {
        #[reflect(ignore)]
        road: Option<Road>,
        #[reflect(ignore)]
        optimizer: Optimizer,
        #[reflect(ignore)]
        model: Model,
        #[cfg(feature = "twin")]
        #[reflect(ignore)]
        pub prediction: Option<Vec<crate::optimizer::PredictedPose>>,
    }
    impl Freezable for Mpcc {
        fn freeze<E: bincode::enc::Encoder>(
            &self,
            e: &mut E,
        ) -> Result<(), bincode::error::EncodeError> {
            bincode::serde::Compat(&self.road).encode(e)?;
            self.optimizer.encode(e)
        }
        fn thaw<D: bincode::de::Decoder>(
            &mut self,
            d: &mut D,
        ) -> Result<(), bincode::error::DecodeError> {
            self.road = bincode::serde::Compat::decode(d)?.0;
            self.optimizer = Decode::decode(&mut d.with_context(()))?;
            Ok(())
        }
    }
    impl Mpcc {
        fn command(&mut self, m: &VehicleState) -> Option<Controls> {
            let body = m.rotation.inverse() * m.velocity;
            let mut nav = cu_racing_driver::predictor::State::default();
            nav.east = -m.position.z;
            nav.north = -m.position.x;
            nav.yaw = crate::optimizer::heading(m.rotation);
            nav.forward = -body.z;
            nav.left = -body.x;
            let c = self.optimizer.drive(
                &nav,
                self.road.as_deref()?,
                &self.model,
                #[cfg(feature = "twin")]
                self.prediction.as_mut(),
            )?;
            Some(Controls {
                steer: c.angle.get::<cu29::units::si::angle::radian>() / 0.4189,
                pedal: c.pedal,
            })
        }
    }

    impl CuTask for Mpcc {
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
                self.road = Some(track.road.clone());
            }
            *out.payload_mut() = pose
                .payload()
                .filter(|s| !s.lost())
                .and_then(|m| self.command(m));

            Ok(())
        }
    }
}
#[cfg(not(feature = "pursuit"))]
pub use mpcc::Mpcc;

#[cfg(feature = "pursuit")]
mod pursuit {
    use super::*;
    use bevy::math::{Vec3, Vec3Swizzles};
    use bincode::{Decode, Encode};
    use std::sync::Arc;

    #[derive(
        Default, Debug, Clone, Encode, Decode, serde::Serialize, serde::Deserialize, Reflect,
    )]
    pub struct RacingLine(
        #[bincode(with_serde)]
        #[reflect(ignore)]
        Arc<Vec<Vec3>>,
    );

    #[derive(Reflect, serde::Serialize, serde::Deserialize)]
    pub struct LineOptimizer {
        #[reflect(ignore)]
        pending: Option<Arc<Vec<Vec3>>>,
    }
    impl Default for LineOptimizer {
        fn default() -> Self {
            Self {
                pending: Some(Arc::default()),
            }
        }
    }
    freeze_state!(LineOptimizer);

    impl CuTask for LineOptimizer {
        type Resources<'r> = ();
        type Input<'m> = input_msg!(CompletedTrack);
        type Output<'m> = output_msg!(RacingLine);
        fn new(_: Option<&ComponentConfig>, _: ()) -> CuResult<Self> {
            Ok(Self::default())
        }
        fn process(
            &mut self,
            _: &CuContext,
            input: &Self::Input<'_>,
            out: &mut Self::Output<'_>,
        ) -> CuResult<()> {
            out.tov = input.tov;
            out.clear_payload();
            if let Some(track) = input.payload() {
                let mut line = self.pending.take().ok_or("Line already published")?;
                *Arc::get_mut(&mut line).ok_or("Line already shared")? =
                    crate::mapping::racing_line::solve(&track.road);
                out.set_payload(RacingLine(line));
            }

            Ok(())
        }
    }
    #[derive(Default, Reflect, serde::Serialize, serde::Deserialize)]
    pub struct PurePursuit {
        #[reflect(ignore)]
        pub line: Option<Arc<Vec<Vec3>>>,
    }
    freeze_state!(PurePursuit);
    impl PurePursuit {
        fn command(&self, m: &VehicleState) -> Option<Controls> {
            let line = self.line.as_deref()?;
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
                steer: (angle / 0.4189).clamp(-1., 1.),
                pedal: (0.55 * (4. - speed) + 0.04 + 0.65 * grade).clamp(-0.6, 0.45),
            })
        }
    }

    impl CuTask for PurePursuit {
        type Resources<'r> = ();
        type Input<'m> = input_msg!('m, VehicleState, RacingLine);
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
            if let Some(line) = event.payload() {
                self.line = Some(line.0.clone());
            }
            *out.payload_mut() = pose
                .payload()
                .filter(|s| !s.lost())
                .and_then(|m| self.command(m));

            Ok(())
        }
    }
}
#[cfg(feature = "pursuit")]
pub use pursuit::{LineOptimizer, PurePursuit, RacingLine};
