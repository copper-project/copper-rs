//! Refine the surveyed line and follow it with the selected controller.
use crate::car::Controls;
use crate::{
    mapping::localization::VehicleState,
    mapping::track_builder::{CompletedTrack, STATION_SPACING},
    racing_line::{Reference, Search},
};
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

#[cfg(not(feature = "pursuit"))]
mod mpcc {
    use super::*;
    use crate::mapping::Road;
    use crate::optimizer::{Model, Optimizer};

    #[derive(Default, Reflect)]
    pub struct Mpcc {
        #[reflect(ignore)]
        pub(super) road: Option<Road>,
        #[reflect(ignore)]
        pub line: Option<Arc<Reference>>,
        #[reflect(ignore)]
        optimizer: Optimizer,
        #[reflect(ignore)]
        model: Model,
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
        #[cfg(feature = "debug")]
        pub(super) fn calibrations(
            &self,
            pose: Option<&VehicleState>,
            command: Option<&Controls>,
        ) -> CuResult<cu_rerun::Composition<'static>> {
            use cu_rerun::{
                entity, horizontal, rerun::TextDocument, vertical, views::TextDocumentView,
            };
            use cu29::units::si::{f32::Velocity, velocity::meter_per_second};
            let speed = pose.map(|p| {
                [Velocity::new::<meter_per_second>(
                    p.velocity.dot(p.rotation * bevy::math::Vec3::NEG_Z),
                )]
            });
            let curves = crate::calibration::longitudinal_curves(crate::Responses::TABLE);
            let curve = |name: &str, pedal: usize| {
                let line = &curves[pedal];
                let mut value = Default::default();
                let point = speed.as_ref().filter(|x| line.sample(x, &mut value));
                line.view(name, speed.as_ref(), point.map(|_| &value))
            };
            let mut summary = String::from(
                "Cornering gain 0 = front, 1 = rear. Tire curves are static. Skidpad points evaluate both pedal limits at the selected forward speed, with zero sideslip, yaw rate and steering.",
            );
            if let Some(c) = command {
                summary.push_str(&format!(
                    "  Command (ratios)   steering {:.3}   pedal {:.3}",
                    c.steer, c.pedal
                ));
            }
            Ok(vertical([
                self.model.tire_view(),
                horizontal([curve("braking", 0), curve("acceleration", 1)]),
                entity::<TextDocumentView>("operating_point", TextDocument::new(summary)),
            ]))
        }

        #[cfg(any(feature = "twin", target_arch = "wasm32"))]
        pub(crate) fn predict_into(&self, prediction: &mut crate::optimizer::Prediction) {
            if let (Some(road), Some(line)) = (&self.road, &self.line) {
                self.optimizer
                    .predict_into(road, line, &self.model, prediction);
            } else {
                prediction.poses.clear();
            }
        }

        pub(super) fn command(&mut self, m: &VehicleState) -> Option<Controls> {
            self.optimizer
                .drive(m, self.road.as_deref()?, self.line.as_deref()?, &self.model)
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
#[cfg(feature = "pursuit")]
pub use pursuit::PurePursuit;

#[cfg(not(feature = "pursuit"))]
use Mpcc as Controller;
#[cfg(feature = "pursuit")]
use PurePursuit as Controller;

impl CuTask for Controller {
    #[cfg(all(feature = "debug", not(feature = "pursuit")))]
    fn task_representation<'m>()
    -> Option<TaskRepresentation<Self, Self::Input<'m>, Self::Output<'m>>> {
        Some(|task, (pose, _, _), output| task.calibrations(pose.payload(), output.payload()))
    }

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
            #[cfg(not(feature = "pursuit"))]
            {
                self.road = Some(track.road.clone());
            }
            self.line = track.line.clone();
        }
        // Hold the line fixed after the first race lap.
        if let (Some(update), Some(state)) = (line.payload(), pose.payload())
            && state.distance.value < update.0.points.len() as f32 * STATION_SPACING
        {
            self.line = Some(update.0.clone());
        }
        *out.payload_mut() = pose
            .payload()
            .filter(|s| !s.lost())
            .and_then(|m| self.command(m));

        Ok(())
    }
}
