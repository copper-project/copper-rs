use crate::car::Controls;
use crate::perception::corridor::{Corridor, Observation};
use crate::{mapping::localization::VehicleState, perception::measurements::Measurements};
use cu29::prelude::*;

#[derive(Default, Reflect, serde::Serialize, serde::Deserialize)]
pub struct SurveyControl {
    ready: bool,
    steer: f32,
    survey_bonus: f32,
}
impl SurveyControl {
    fn observe(&mut self, c: &Corridor) {
        self.ready = true;
        let (offset, ahead, sight) = (c.offset.value, c.ahead.value, c.sight.value);
        self.steer = (-1.25 * offset - 1.5 * (ahead - offset)).clamp(-1., 1.);
        let target = survey_speed(sight, self.steer);
        // Limit the increase to 2 m/s² at 40 Hz.
        self.survey_bonus = (self.survey_bonus + 0.05).min(target - 3.);
    }
    fn command(&self, grade: f32, speed: f32) -> Controls {
        let pedal = if !self.ready {
            0.
        } else {
            (0.55 * (3. + self.survey_bonus - speed) + 0.04 + 0.65 * grade).clamp(-0.45, 0.35)
        };

        Controls {
            steer: self.steer,
            pedal,
        }
    }
}
// Keep 3 m of preview at corner entry plus 0.8 m for response delay.
fn survey_speed(sight: f32, steer: f32) -> f32 {
    let braking_distance = (sight - 3.8).max(0.);
    let limit = (3.0_f32.powi(2) + 2. * 3. * braking_distance)
        .sqrt()
        .min(4.);
    3. + (limit - 3.) * (1. - steer.abs() / 0.12).clamp(0., 1.)
}

crate::state::freeze_state!(SurveyControl);

impl CuTask for SurveyControl {
    type Resources<'r> = ();
    type Input<'m> = input_msg!('m, VehicleState, Observation, Measurements, bool);
    type Output<'m> = output_msg!(Controls);
    fn new(_: Option<&ComponentConfig>, _: ()) -> CuResult<Self> {
        Ok(Self::default())
    }
    fn process(
        &mut self,
        _: &CuContext,
        (pose, corridor, measurements, completed): &Self::Input<'_>,
        out: &mut Self::Output<'_>,
    ) -> CuResult<()> {
        out.tov = measurements.tov;
        out.clear_payload();
        if completed.payload() == Some(&true) {
            // End the survey at lap closure, latching full braking.
            return Ok(());
        }
        if let (Some(state), Some(f)) = (pose.payload(), measurements.payload()) {
            match corridor.payload() {
                Some(Observation::Visible(c)) => self.observe(c),
                Some(Observation::Lost) => self.survey_bonus = 0.,
                None => {}
            }
            if state.missing > 12 {
                self.survey_bonus = 0.;
            }
            if !state.lost() {
                let grade = (state.rotation * bevy::math::Vec3::NEG_Z).y;
                out.set_payload(self.command(grade, f.speed.value));
            }
        }

        Ok(())
    }
}
#[cfg(test)]
mod tests {
    use super::*;
    use crate::perception::corridor::detect;
    use cu_hokuyo::Scan;

    #[test]
    fn lost_walls_cancel_preview_before_the_scan_timeout() {
        let ctx = CuContext::new_with_clock();
        let mut controller = SurveyControl::default();
        let mut pose = CuMsg::new(Some(VehicleState::default()));
        let mut f = Measurements::default();
        f.speed.value = 3.;
        let measurements = CuMsg::new(Some(f));
        let mut clear = Corridor::default();
        clear.sight.value = 6.;
        let mut out = CuMsg::new(None);
        for (gap, obs, expected) in [
            (0, Some(Observation::Visible(clear.clone())), 0.0675),
            (6, None, 0.0675),
            (7, Some(Observation::Lost), 0.04),
            (0, Some(Observation::Visible(clear)), 0.0675),
            (13, None, 0.04),
        ] {
            pose.payload_mut().as_mut().unwrap().missing = gap;
            controller
                .process(
                    &ctx,
                    &(
                        &pose,
                        &CuMsg::new(obs),
                        &measurements,
                        &CuMsg::new(Some(false)),
                    ),
                    &mut out,
                )
                .unwrap();
            assert!((out.payload().unwrap().pedal - expected).abs() < 1e-6);
        }
    }

    #[test]
    fn survey_only_accelerates_with_clear_preview() {
        let mut controller = SurveyControl::default();
        let mut scan = Scan {
            ranges_mm: vec![0; 1081],
        };
        for step in [180, 900] {
            scan.ranges_mm[step - 4..=step + 4].fill(1200);
        }
        for step in [492, 588] {
            scan.ranges_mm[step - 4..=step + 4].fill(5750);
        }
        for step in [540, 492, 588] {
            for _ in 0..21 {
                controller.observe(&detect(&scan).unwrap());
            }
            assert_eq!(controller.survey_bonus, 1.);
            scan.ranges_mm[step - 4..=step + 4].fill(if step == 540 { 3500 } else { 0 });
            controller.observe(&detect(&scan).unwrap());
            assert_eq!(controller.survey_bonus, 0.);
            scan.ranges_mm[step - 4..=step + 4].fill(if step == 540 { 0 } else { 5750 });
        }
        assert_eq!(survey_speed(6., 0.2), 3.);
        assert!(survey_speed(4.3, 0.) > 3. && survey_speed(4.3, 0.) < 4.);
    }
}
