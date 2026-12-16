//! Periodic navigation broadcasts and a receiver-local ORCA neighborhood.
use crate::{
    COUNT,
    epoch::{flight_tick, report_due},
    flight::{DT, HORIZON, HZ, MAX_MARGIN, Motion, RADIUS, SPEED, Traffic, navigation},
    link::{Membership, Motions, drone_sample},
};
use cu_gnss_payloads::GnssFixSolution;
use cu_sensor_payloads::BarometerPayload;
use cu29::{bincode, prelude::*};
use glam::Vec3;

#[derive(
    Default,
    Debug,
    Clone,
    Copy,
    Reflect,
    serde::Serialize,
    serde::Deserialize,
    bincode::Encode,
    bincode::Decode,
)]
#[bincode(crate = "cu29::bincode")]
pub struct Observation {
    pub tick: u64,
    pub motion: Motion,
}

#[derive(Reflect, bincode::Encode, bincode::Decode)]
#[reflect(from_reflect = false)]
#[bincode(crate = "cu29::bincode")]
pub struct Neighbors {
    latest: [Option<Observation>; COUNT],
    membership: CuLatchedState<Membership>,
}

impl Freezable for Neighbors {
    fn freeze<E: bincode::enc::Encoder>(
        &self,
        e: &mut E,
    ) -> Result<(), bincode::error::EncodeError> {
        bincode::Encode::encode(self, e)
    }
    fn thaw<D: bincode::de::Decoder>(
        &mut self,
        d: &mut D,
    ) -> Result<(), bincode::error::DecodeError> {
        *self = bincode::Decode::decode(d)?;
        Ok(())
    }
}

impl Neighbors {
    fn observe(
        &mut self,
        own: usize,
        now: u64,
        samples: impl IntoIterator<Item = (usize, Observation)>,
        changes: Option<&Membership>,
    ) {
        let Some(view) =
            crate::peer::latch_membership(&mut self.membership, &mut self.latest, changes)
        else {
            return;
        };
        for (id, obs) in samples {
            if id < COUNT
                && id != own
                && view.contains(id as u32)
                && obs.tick <= now
                && self.latest[id].is_none_or(|old| old.tick < obs.tick)
                && obs.motion.is_finite()
            {
                self.latest[id] = Some(obs);
            }
        }
    }

    fn nearby(&mut self, now: u64, local: Vec3) -> Traffic {
        // Iterate in ID order so delivery order cannot reorder ORCA constraints.
        let range = 2. * (SPEED * HORIZON + RADIUS) + MAX_MARGIN;
        let mut traffic = Vec::new();
        for slot in &mut self.latest {
            let Some(obs) = *slot else { continue };
            let age = now.saturating_sub(obs.tick);
            if age >= u64::from(HZ / 2) {
                *slot = None;
                continue;
            }
            let v = obs.motion.metres_per_second();
            let predicted = obs.motion.metres() + v * (age as f32 * DT);
            if local.distance_squared(predicted) < range * range {
                traffic.push(Motion::new(predicted, v));
            }
        }
        traffic
    }
}

impl CuTask for Neighbors {
    type Resources<'r> = ();
    type Input<'m> = input_msg!('m, Motions, BarometerPayload, GnssFixSolution, Membership);
    type Output<'m> = output_msg!(Traffic, Observation);
    fn new(_: Option<&ComponentConfig>, _: ()) -> CuResult<Self> {
        Ok(Self {
            latest: [None; COUNT],
            membership: CuLatchedState::new(),
        })
    }
    fn process(
        &mut self,
        ctx: &CuContext,
        (observations, barometer, gnss, membership): &Self::Input<'_>,
        out: &mut Self::Output<'_>,
    ) -> CuResult<()> {
        let sender = ctx.instance_id() as usize;
        let tick = flight_tick(ctx);
        out.0.clear_payload();
        out.1.clear_payload();
        self.observe(
            sender,
            tick,
            observations
                .payload()
                .into_iter()
                .flat_map(|b| &b.0)
                .filter_map(|msg| {
                    drone_sample(ctx.subsystem_code(), msg).map(|(id, &obs)| (id, obs))
                }),
            membership.payload(),
        );
        if let (Some(&baro), Some(&fix)) = (
            barometer.payload(),
            gnss.payload().filter(|f| f.gnss_fix_ok),
        ) {
            let motion = navigation(fix, baro);
            if motion.is_finite() {
                if report_due(tick, sender) {
                    out.1.set_payload(Observation { tick, motion });
                    out.1.tov = gnss.tov;
                }
                out.0.set_payload(self.nearby(tick, motion.metres()));
                out.0.tov = gnss.tov;
            }
        }
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn predicts_in_id_order_and_drops_invalid_stale_or_departed_peers() {
        let mut task = Neighbors::new(None, ()).unwrap();
        let sample = |sender, tick, x| {
            (
                sender,
                Observation {
                    tick,
                    motion: Motion::new(Vec3::new(x, 0., 0.), Vec3::X),
                },
            )
        };
        let range = 2. * (SPEED * HORIZON + RADIUS) + MAX_MARGIN;
        let mut inbox = vec![
            sample(3, 12, 3.),
            sample(1, 12, 1.),
            sample(1, 10, 9.),
            sample(1, 12, 9.),
            sample(1, 25, 9.),
            sample(1, 13, f32::NAN),
            sample(0, 12, 0.),
            sample(COUNT, 12, 0.),
            sample(2, 12, 20.),
            sample(4, 12, -range - 0.05),
        ];
        let mut view = Membership::default();
        for id in 0..5 {
            view.set(id, true);
        }
        task.observe(0, 24, inbox.iter().copied(), Some(&view));
        let traffic = task.nearby(24, Vec3::ZERO);
        assert_eq!(traffic.len(), 3);
        assert_eq!(traffic[0].metres().x, 1.1);
        assert_eq!(traffic[1].metres().x, 3.1);
        assert!((traffic[2].metres().x + range - 0.05).abs() < 1e-5);
        view.set(1, false);
        task.observe(0, 25, inbox.iter().copied(), Some(&view));
        assert_eq!(task.nearby(25, Vec3::ZERO).len(), 2);
        inbox = vec![sample(1, 26, 1.)];
        task.observe(0, 26, inbox.iter().copied(), None);
        assert_eq!(task.nearby(26, Vec3::ZERO).len(), 2);
        view.set(1, true);
        task.observe(0, 27, [], Some(&view));
        assert_eq!(task.nearby(27, Vec3::ZERO).len(), 2);
        task.observe(0, 28, inbox.iter().copied(), None);
        assert_eq!(task.nearby(28, Vec3::ZERO).len(), 3);
        assert!(task.nearby(26 + u64::from(HZ / 2), Vec3::ZERO).is_empty());
    }
}
