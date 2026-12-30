//! Close the measured centerline and publish it once.
use crate::track::NOMINAL_LIMIT;
use crate::{
    control::race::LineSearchRequest,
    mapping::Road,
    mapping::localization::VehicleState,
    perception::corridor::{Corridor, Observation},
    racing_line::Reference,
    track::Section,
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
    #[bincode(with_serde)]
    #[reflect(ignore)]
    pub(crate) line: Option<Arc<Reference>>,
}

#[derive(Reflect, serde::Serialize, serde::Deserialize)]
pub struct TrackBuilder {
    pub(crate) trace: Vec<SurveySample>,
    // Reserve the shared owner at construction, before the control loop.
    #[reflect(ignore)]
    pending: Option<Road>,
    #[reflect(ignore)]
    completed: Option<CompletedTrack>,
}

#[derive(Clone, Copy, Debug, PartialEq, Reflect, serde::Serialize, serde::Deserialize)]
pub(crate) struct SurveySample {
    pub(crate) center: Vec3,
    pub(crate) walls: [Option<Vec3>; 2],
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
crate::state::freeze_state!(TrackBuilder);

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
        if self
            .trace
            .last()
            .is_none_or(|p| p.center.distance(center) > 0.075)
        {
            let right = state.rotation * Vec3::X;
            let walls = [
                c.walls[0].map(|distance| center + right * (-distance.value - offset)),
                c.walls[1].map(|distance| center + right * (distance.value - offset)),
            ];
            self.trace.push(SurveySample { center, walls });
        }
        if self.trace.len() >= 2
            && state.distance.value > 30.
            && center.x.abs() < 6.
            && center.z.abs() < 6.
            && (state.rotation * Vec3::NEG_Z).z < -0.9
            && center.z < 0.
            && self.trace[self.trace.len() - 2].center.z >= 0.
        {
            let mut start = state.clone();
            start.distance = Default::default();
            let offset = center - self.trace[0].center;
            start.position -= offset;
            let n = self.trace.len() - 1;
            for (i, sample) in self.trace.iter_mut().enumerate() {
                let drift = offset * (i as f32 / n as f32);
                sample.center -= drift;
                for wall in sample.walls.iter_mut().flatten() {
                    *wall -= drift;
                }
            }

            let mut road = self.pending.take().ok_or("Track already published")?;
            *Arc::get_mut(&mut road).ok_or("Survey road already shared")? = resample(&self.trace);
            self.completed = Some(CompletedTrack {
                road,
                start,
                line: None,
            });
            self.trace.clear();
        }
        Ok(())
    }
}

/// Deliver the corrected pose and shared centerline once, on the first race sample.
#[derive(Default, Reflect, serde::Serialize, serde::Deserialize)]
pub struct RaceMap {
    #[cfg(test)]
    #[serde(skip)]
    pub(crate) fixed_line: bool,
    #[reflect(ignore)]
    track: Option<CompletedTrack>,
}
crate::state::freeze_state!(RaceMap);

pub fn finish_survey(old: &mut TrackBuilder, next: &mut RaceMap) -> CuResult<()> {
    let mut track = old.completed.take().ok_or("Survey has not closed")?;
    #[cfg(test)]
    if next.fixed_line {
        track.line = Some(Arc::new(crate::racing_line::solve(&track.road)));
        next.track = Some(track);
        return Ok(());
    }
    track.line = Some(Arc::new(crate::racing_line::seed(&track.road)));
    next.track = Some(track);
    Ok(())
}

impl CuTask for RaceMap {
    type Resources<'r> = ();
    type Input<'m> = input_msg!(crate::perception::measurements::Measurements);
    type Output<'m> = output_msg!('m, CompletedTrack, LineSearchRequest);
    fn new(_: Option<&ComponentConfig>, _: ()) -> CuResult<Self> {
        Ok(Self::default())
    }
    fn process(
        &mut self,
        ctx: &CuContext,
        input: &Self::Input<'_>,
        out: &mut Self::Output<'_>,
    ) -> CuResult<()> {
        let (map, search) = out;
        map.tov = input.tov;
        search.tov = input.tov;
        let track = self.track.take();
        #[cfg(test)]
        if self.fixed_line {
            *map.payload_mut() = track;
            search.clear_payload();
            return Ok(());
        }
        let ticks = ctx.cl_id();
        *search.payload_mut() = if let Some(track) = &track {
            Some(LineSearchRequest::Start(track.clone()))
        } else if ticks < 3000 && ticks.is_multiple_of(50) {
            Some(LineSearchRequest::Continue)
        } else {
            None
        };
        *map.payload_mut() = track;
        Ok(())
    }
}

pub(crate) const STATION_SPACING: f32 = 0.1;

pub(crate) fn resample(samples: &[SurveySample]) -> Vec<Section> {
    let mut arc = vec![0.];
    for w in samples.windows(2) {
        arc.push(arc.last().unwrap() + w[0].center.distance(w[1].center));
    }
    let len = *arc.last().unwrap();
    let n = (len / STATION_SPACING).round() as usize;
    if n < 3 {
        return Vec::new();
    }
    let stations: Vec<_> = (0..n)
        .map(|i| {
            let s = i as f32 * len / n as f32;
            let j = arc.partition_point(|&a| a <= s) - 1;
            let t = (s - arc[j]) / (arc[j + 1] - arc[j]);
            let [a, b] = [samples[j], samples[j + 1]];
            SurveySample {
                center: a.center.lerp(b.center, t),
                walls: std::array::from_fn(|i| match (a.walls[i], b.walls[i]) {
                    (Some(a), Some(b)) => Some(a.lerp(b, t)),
                    (Some(wall), None) => Some(wall + (b.center - a.center) * t),
                    (None, Some(wall)) => Some(wall + (a.center - b.center) * (1. - t)),
                    (None, None) => None,
                }),
            }
        })
        .collect();
    let mut p: Vec<_> = stations.iter().map(|sample| sample.center).collect();
    for _ in 0..3 {
        p = (0..n)
            .map(|i| (0..9).map(|j| p[(i + n + j - 4) % n]).sum::<Vec3>() / 9.)
            .collect();
    }
    (0..n)
        .map(|i| {
            let right = (p[(i + 1) % n] - p[(i + n - 1) % n])
                .cross(Vec3::Y)
                .normalize();
            let mut section = Section::new(p[i], right);
            section.limits = std::array::from_fn(|side| {
                stations[i].walls[side].map_or(NOMINAL_LIMIT, |wall| {
                    let sign = if side == 0 { -1. } else { 1. };
                    let distance = sign * (wall - section.center).dot(right);
                    // Preserve the nominal corridor through small scan and pose errors.
                    if (distance - NOMINAL_LIMIT).abs() < 0.06 {
                        NOMINAL_LIMIT
                    } else {
                        distance
                    }
                })
            });
            section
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
    let mut event = (CuMsg::new(None), CuMsg::new(None));
    map.process(&ctx, &CuMsg::new(None), &mut event).unwrap();
    let track = event.0.payload().unwrap();
    assert!(matches!(
        event.1.payload(),
        Some(LineSearchRequest::Start(_))
    ));
    assert_eq!(Arc::as_ptr(&track.road), addr);
    assert_eq!(track.start.distance.value, 0.);
    assert!(track.start.position.x.abs() < 1e-5);
    assert_eq!(track.road.len(), 314);
    for w in track.road.windows(2) {
        assert!((w[0].center.distance(w[1].center) - STATION_SPACING).abs() < 0.002);
    }
    map.process(&ctx, &CuMsg::new(None), &mut event).unwrap();
    assert!(event.0.payload().is_none());
}

#[test]
fn resampling_preserves_a_one_sided_constriction() {
    let samples: Vec<_> = (0..=640)
        .map(|i| {
            let angle = i as f32 * std::f32::consts::TAU / 640.;
            let right = -Vec3::new(angle.cos(), 0., angle.sin());
            let center = -right * 10.;
            let width = if (140..=150).contains(&i) {
                0.34
            } else {
                NOMINAL_LIMIT
            };
            SurveySample {
                center,
                walls: [
                    Some(center - right * NOMINAL_LIMIT),
                    Some(center + right * width),
                ],
            }
        })
        .collect();
    let road = resample(&samples);
    assert!(
        road.iter()
            .any(|s| s.limits[0] == NOMINAL_LIMIT && s.limits[1] < 0.36)
    );
    assert!(road.iter().all(|s| s.limits[0] == NOMINAL_LIMIT));
}
