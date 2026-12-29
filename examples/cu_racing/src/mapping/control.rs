use super::{
    localization::VehicleState,
    racing_line::{Reference, Search},
    track_builder::{CompletedTrack, STATION_SPACING},
};
use crate::car::Controls;
use bincode::{Decode, Encode};
use cu29::cutask_anytime::{AnytimeStatus, CuAnytimeTask, Quality, quality_from_f32};
use cu29::prelude::*;
use std::sync::Arc;

#[derive(Default, Debug, Clone, Encode, Decode, serde::Serialize, serde::Deserialize, Reflect)]
pub struct RacingLine(
    #[bincode(with_serde)]
    #[reflect(ignore)]
    Arc<Reference>,
);

#[derive(Default, Debug, Clone, Encode, Decode, serde::Serialize, serde::Deserialize, Reflect)]
pub enum LineSearchRequest {
    Start(CompletedTrack),
    #[default]
    Continue,
}

#[derive(Default, Reflect)]
pub struct LineOptimizer {
    #[reflect(ignore)]
    search: Option<Search>,
    #[reflect(ignore)]
    published: Option<(Arc<Reference>, Quality)>,
    #[reflect(ignore)]
    next: Option<(Arc<Reference>, Quality)>,
}
// Replay injects the published reference from the log.
impl Freezable for LineOptimizer {}

impl CuAnytimeTask for LineOptimizer {
    type Resources<'r> = ();
    type Input<'m> = input_msg!(LineSearchRequest);
    type Output<'m> = output_msg!(RacingLine);
    type Quality = Quality;

    fn new(_: Option<&ComponentConfig>, _: ()) -> CuResult<Self> {
        Ok(Self::default())
    }

    fn base(
        &mut self,
        _: &CuContext,
        input: &Self::Input<'_>,
        out: &mut Self::Output<'_>,
    ) -> CuResult<AnytimeStatus<Quality>> {
        out.tov = input.tov;
        if let Some(LineSearchRequest::Start(track)) = input.payload() {
            #[cfg(test)]
            if std::env::var_os("COPPER_LAGUNA_FIXED_LINE").is_some() {
                return Ok(AnytimeStatus::Converged(quality_from_f32(0.)));
            }
            self.published = track.line.clone().map(|line| (line, quality_from_f32(0.)));
            self.search = track
                .line
                .as_ref()
                .filter(|_| track.road.len() >= 20)
                .map(|line| Search::new(track.road.clone(), line));
        }
        Ok(match &self.published {
            Some((_, quality)) if self.search.is_some() => AnytimeStatus::Improved(*quality),
            _ => AnytimeStatus::Converged(quality_from_f32(0.)),
        })
    }

    fn refine(
        &mut self,
        _: &CuContext,
        out: &mut Self::Output<'_>,
    ) -> CuResult<AnytimeStatus<Quality>> {
        let search = self.search.as_mut().ok_or("Missing racing line search")?;
        if !search.finished() {
            search.refine();
        }
        let (current, quality) = self
            .published
            .as_ref()
            .ok_or("Missing active racing line")?;
        if let Some((line, score)) = search.next_reference(current) {
            let score = quality_from_f32(score);
            if self.next.as_ref().is_none_or(|(_, best)| score >= *best) {
                let line = Arc::new(line);
                out.set_payload(RacingLine(line.clone()));
                self.next = Some((line, score));
            }
        }
        let quality = self.next.as_ref().map_or(*quality, |(_, score)| *score);
        Ok(if search.finished() {
            AnytimeStatus::Converged(quality)
        } else {
            AnytimeStatus::Improved(quality)
        })
    }

    fn postprocess(&mut self, _: &CuContext) -> CuResult<()> {
        if let Some(next) = self.next.take() {
            self.published = Some(next);
        } else if self.search.as_ref().is_some_and(Search::finished) {
            self.search = None;
        }
        Ok(())
    }
}

fn select_line(
    current: &mut Option<Arc<Reference>>,
    track: Option<&CompletedTrack>,
    update: Option<&RacingLine>,
    pose: Option<&VehicleState>,
) {
    if let Some(track) = track {
        *current = track.line.clone();
    }
    if let (Some(update), Some(pose)) = (update, pose)
        && pose.distance.value < update.0.points.len() as f32 * STATION_SPACING
    {
        *current = Some(update.0.clone());
    }
}

#[cfg(not(feature = "pursuit"))]
mod mpcc {
    use super::*;
    use crate::mapping::Road;
    use crate::optimizer::{Model, Optimizer};

    #[derive(Default, Reflect)]
    pub struct Mpcc {
        #[reflect(ignore)]
        road: Option<Road>,
        #[reflect(ignore)]
        pub line: Option<Arc<Reference>>,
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
            bincode::serde::Compat(&self.line).encode(e)?;
            self.optimizer.encode(e)
        }
        fn thaw<D: bincode::de::Decoder>(
            &mut self,
            d: &mut D,
        ) -> Result<(), bincode::error::DecodeError> {
            self.road = bincode::serde::Compat::decode(d)?.0;
            self.line = bincode::serde::Compat::decode(d)?.0;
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
                self.line.as_deref()?,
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
        type Input<'m> = input_msg!('m, VehicleState, CompletedTrack, RacingLine);
        type Output<'m> = output_msg!(Controls);
        fn new(_: Option<&ComponentConfig>, _: ()) -> CuResult<Self> {
            Ok(Self::default())
        }
        fn process(
            &mut self,
            _: &CuContext,
            (pose, event, line): &Self::Input<'_>,
            out: &mut Self::Output<'_>,
        ) -> CuResult<()> {
            out.tov = pose.tov;
            if let Some(track) = event.payload() {
                self.road = Some(track.road.clone());
            }
            select_line(
                &mut self.line,
                event.payload(),
                line.payload(),
                pose.payload(),
            );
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

    #[derive(Default, Reflect, serde::Serialize, serde::Deserialize)]
    pub struct PurePursuit {
        #[reflect(ignore)]
        pub line: Option<Arc<Reference>>,
    }
    freeze_state!(PurePursuit);
    impl PurePursuit {
        fn command(&self, m: &VehicleState) -> Option<Controls> {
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
                steer: (angle / 0.4189).clamp(-1., 1.),
                pedal: (0.55 * (4. - speed) + 0.04 + 0.65 * grade).clamp(-0.6, 0.45),
            })
        }
    }

    impl CuTask for PurePursuit {
        type Resources<'r> = ();
        type Input<'m> = input_msg!('m, VehicleState, CompletedTrack, RacingLine);
        type Output<'m> = output_msg!(Controls);
        fn new(_: Option<&ComponentConfig>, _: ()) -> CuResult<Self> {
            Ok(Self::default())
        }
        fn process(
            &mut self,
            _: &CuContext,
            (pose, event, line): &Self::Input<'_>,
            out: &mut Self::Output<'_>,
        ) -> CuResult<()> {
            out.tov = pose.tov;
            select_line(
                &mut self.line,
                event.payload(),
                line.payload(),
                pose.payload(),
            );
            *out.payload_mut() = pose
                .payload()
                .filter(|s| !s.lost())
                .and_then(|m| self.command(m));

            Ok(())
        }
    }
}
#[cfg(feature = "pursuit")]
pub use pursuit::PurePursuit;
