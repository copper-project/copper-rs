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
}
impl Default for TrackBuilder {
    fn default() -> Self {
        Self {
            trace: Vec::new(),
            pending: Some(Arc::default()),
        }
    }
}
freeze_state!(TrackBuilder);

impl CuTask for TrackBuilder {
    type Resources<'r> = ();
    type Input<'m> = input_msg!('m, VehicleState, Observation);
    type Output<'m> = (CuMsg<bool>, CuMsg<CompletedTrack>);
    fn new(_: Option<&ComponentConfig>, _: ()) -> CuResult<Self> {
        Ok(Self::default())
    }
    fn process(
        &mut self,
        _: &CuContext,
        (pose, corridor): &Self::Input<'_>,
        out: &mut Self::Output<'_>,
    ) -> CuResult<()> {
        let (mapped, event) = out;
        event.tov = pose.tov;
        event.clear_payload();
        if self.pending.is_some()
            && let (Some(state), Some(Observation::Visible(c))) =
                (pose.payload(), corridor.payload())
        {
            self.observe(state, c, event)?;
        }
        // This signal is delivered on the following tick to disable survey work.
        mapped.tov = pose.tov;
        mapped.set_payload(self.pending.is_none());

        Ok(())
    }
}
impl TrackBuilder {
    fn observe(
        &mut self,
        state: &VehicleState,
        c: &Corridor,
        event: &mut CuMsg<CompletedTrack>,
    ) -> CuResult<()> {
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
            event.set_payload(CompletedTrack { road, start });
            self.trace.clear();
        }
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
    let mut out = (CuMsg::new(None), CuMsg::new(None));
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
        assert_eq!(out.1.payload().is_some(), i == 360);
        assert_eq!(out.0.payload(), Some(&(i == 360)));
    }
    let track = out.1.payload().unwrap();
    assert_eq!(track.start.distance.value, 0.);
    assert!(track.start.position.x.abs() < 1e-5);
    assert_eq!(track.road.len(), 314);
    for w in track.road.windows(2) {
        assert!((w[0].center.distance(w[1].center) - STATION_SPACING).abs() < 0.002);
    }
    builder
        .process(&ctx, &(&CuMsg::new(None), &walls), &mut out)
        .unwrap();
    assert!(out.1.payload().is_none());
    assert_eq!(out.0.payload(), Some(&true));
}
