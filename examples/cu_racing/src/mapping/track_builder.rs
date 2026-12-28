//! Close the measured centerline and publish it once.
use super::{
    Road, Section,
    corridor::{Corridor, Observation},
    localization::VehicleState,
};
use bevy::math::Vec3;
use bincode::{Decode, Encode};
use cu29::prelude::*;
use std::sync::Arc;

#[derive(Default, Debug, Clone, Encode, Decode, serde::Serialize, serde::Deserialize, Reflect)]
pub struct CompletedTrack {
    #[bincode(with_serde)]
    #[reflect(ignore)]
    pub road: Road,
    pub start: VehicleState,
}

#[derive(Reflect, serde::Serialize, serde::Deserialize)]
pub struct TrackBuilder {
    pub trace: Vec<Vec3>,
    // Reserve the shared owner at construction, before the control loop.
    #[reflect(ignore)]
    pending: Option<Road>,
    #[reflect(ignore)]
    completed: Option<CompletedTrack>,
}
impl Default for TrackBuilder {
    fn default() -> Self {
        Self {
            trace: Vec::new(),
            pending: Some(Arc::default()),
            completed: None,
        }
    }
}
freeze_state!(TrackBuilder);

impl CuTask for TrackBuilder {
    type Resources<'r> = ();
    type Input<'m> = input_msg!('m, VehicleState, Observation);
    type Output<'m> = CuMsg<bool>;
    fn new(_: Option<&ComponentConfig>, _: ()) -> CuResult<Self> {
        Ok(Self::default())
    }
    fn process(
        &mut self,
        _: &CuContext,
        (pose, corridor): &Self::Input<'_>,
        out: &mut Self::Output<'_>,
    ) -> CuResult<()> {
        if self.pending.is_some()
            && let (Some(state), Some(Observation::Visible(c))) =
                (pose.payload(), corridor.payload())
        {
            self.observe(state, c)?;
        }
        out.tov = pose.tov;
        out.set_payload(self.ready());

        Ok(())
    }
}
impl TrackBuilder {
    pub fn ready(&self) -> bool {
        self.completed.is_some()
    }
    fn observe(&mut self, state: &VehicleState, c: &Corridor) -> CuResult<()> {
        let offset = c.offset.value;
        let center = state.position + state.rotation * Vec3::new(offset, 0., -0.12);
        if self.trace.last().is_none_or(|p| p.distance(center) > 0.075) {
            self.trace.push(center);
        }
        if self.trace.len() >= 2
            && state.distance.value > 30.
            && center.x.abs() < 6.
            && center.z.abs() < 6.
            && (state.rotation * Vec3::NEG_Z).z < -0.9
            && center.z < 0.
            && self.trace[self.trace.len() - 2].z >= 0.
        {
            let mut start = state.clone();
            start.distance = Default::default();
            let offset = center - self.trace[0];
            start.position -= offset;
            let n = self.trace.len() - 1;
            for (i, p) in self.trace.iter_mut().enumerate() {
                *p -= offset * (i as f32 / n as f32);
            }

            let mut road = self.pending.take().ok_or("Track already published")?;
            *Arc::get_mut(&mut road).ok_or("Survey road already shared")? = resample(&self.trace);
            self.completed = Some(CompletedTrack { road, start });
            self.trace.clear();
        }
        Ok(())
    }
}

/// Deliver the corrected pose and shared centerline once, on the first race sample.
#[derive(Default, Reflect, serde::Serialize, serde::Deserialize)]
pub struct RaceMap {
    #[reflect(ignore)]
    track: Option<CompletedTrack>,
}
freeze_state!(RaceMap);

pub fn finish_survey(old: &mut TrackBuilder, next: &mut RaceMap) -> CuResult<()> {
    next.track = Some(old.completed.take().ok_or("Survey has not closed")?);
    Ok(())
}

impl CuTask for RaceMap {
    type Resources<'r> = ();
    type Input<'m> = input_msg!(super::measurements::Measurements);
    type Output<'m> = output_msg!(CompletedTrack);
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
        *out.payload_mut() = self.track.take();
        Ok(())
    }
}

pub(crate) const STATION_SPACING: f32 = 0.1;

pub(super) fn resample(points: &[Vec3]) -> Vec<Section> {
    let mut arc = vec![0.];
    for w in points.windows(2) {
        arc.push(arc.last().unwrap() + w[0].distance(w[1]));
    }
    let len = *arc.last().unwrap();
    let n = (len / STATION_SPACING).round() as usize;
    let mut p: Vec<_> = (0..n)
        .map(|i| {
            let s = i as f32 * len / n as f32;
            let j = arc.partition_point(|&a| a <= s) - 1;
            points[j].lerp(points[j + 1], (s - arc[j]) / (arc[j + 1] - arc[j]))
        })
        .collect();
    for _ in 0..3 {
        p = (0..n)
            .map(|i| (0..9).map(|j| p[(i + n + j - 4) % n]).sum::<Vec3>() / 9.)
            .collect();
    }
    (0..n)
        .map(|i| Section {
            center: p[i],
            right: (p[(i + 1) % n] - p[(i + n - 1) % n])
                .cross(Vec3::Y)
                .normalize(),
        })
        .collect()
}

#[test]
fn closing_the_loop_corrects_drift_and_publishes_once() {
    let mut builder = TrackBuilder::default();
    let ctx = CuContext::new_with_clock();
    let mut out = CuMsg::new(None);
    let walls = CuMsg::new(Some(Observation::Visible(Corridor::default())));
    let mut state = VehicleState::default();
    for i in 0..=360 {
        let angle = (i as f32).to_radians();
        let drift = i as f32 / 360.;
        state.position = Vec3::new(
            5. * (1. - angle.cos()) + drift,
            0.,
            0.12 - 5. * angle.sin() - 0.02,
        );
        state.distance.value = angle * 5.;
        builder
            .process(&ctx, &(&CuMsg::new(Some(state.clone())), &walls), &mut out)
            .unwrap();
        assert_eq!(builder.ready(), i == 360);
        assert_eq!(out.payload(), Some(&(i == 360)));
    }
    let mut map = RaceMap::default();
    let addr = Arc::as_ptr(&builder.completed.as_ref().unwrap().road);
    finish_survey(&mut builder, &mut map).unwrap();
    assert!(finish_survey(&mut builder, &mut map).is_err());
    let mut event = CuMsg::new(None);
    map.process(&ctx, &CuMsg::new(None), &mut event).unwrap();
    let track = event.payload().unwrap();
    assert_eq!(Arc::as_ptr(&track.road), addr);
    assert_eq!(track.start.distance.value, 0.);
    assert!(track.start.position.x.abs() < 1e-5);
    assert_eq!(track.road.len(), 314);
    for w in track.road.windows(2) {
        assert!((w[0].center.distance(w[1].center) - STATION_SPACING).abs() < 0.002);
    }
    map.process(&ctx, &CuMsg::new(None), &mut event).unwrap();
    assert!(event.payload().is_none());
}
