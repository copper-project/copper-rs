//! Independent transient tire adhesion, indexed by loaded tread travel.
use bevy::prelude::*;

#[derive(Resource, Default)]
pub struct Grip(pub Option<u32>);

impl Grip {
    pub fn interactive() -> Self {
        use std::time::SystemTime;
        let seed = match std::env::var("CU_RACING_GRIP_SEED") {
            Ok(s) if s == "dry" => None,
            Ok(s) => Some(s.parse().expect("CU_RACING_GRIP_SEED expects dry or a u32")),
            Err(std::env::VarError::NotPresent) => Some(
                SystemTime::now()
                    .duration_since(SystemTime::UNIX_EPOCH)
                    .unwrap_or_default()
                    .subsec_nanos(),
            ),
            Err(e) => panic!("Invalid CU_RACING_GRIP_SEED {e}"),
        };
        Self(seed)
    }
}

#[derive(Default, Clone, Copy)]
pub struct Adhesion {
    event: u32,
    remaining: f32,
    length: f32,
    peak: f32,
}

impl Adhesion {
    pub fn advance(&mut self, seed: u32, wheel: usize, travel: f32) -> f32 {
        self.remaining -= travel;
        if self.remaining <= 0. {
            // SplitMix64 finalizer, keyed by run, wheel and event. Keep the
            // substep overshoot so timing follows distance across step sizes.
            let key = (u64::from(seed) << 32) | u64::from(self.event);
            let mut h = key.wrapping_add((wheel as u64 + 1).wrapping_mul(0x9e3779b97f4a7c15));
            h = (h ^ (h >> 30)).wrapping_mul(0xbf58476d1ce4e5b9);
            h = (h ^ (h >> 27)).wrapping_mul(0x94d049bb133111eb);
            h ^= h >> 31;
            let unit = |shift: u32| ((h >> shift) & 65535) as f32 / 65535.;
            self.length = 0.03 + 0.05 * unit(16);
            self.peak = 0.05 + 0.10 * unit(32);
            self.remaining += 1. + 3. * unit(0) + self.length;
            self.event = self.event.wrapping_add(1);
        }
        if self.remaining >= self.length {
            return 0.;
        }
        let t = self.remaining / self.length;
        self.peak * (4. * t * (1. - t))
    }
}

#[test]
fn losses_follow_centimeters_of_travel_and_replay_per_wheel() {
    let trace = |seed, wheel| {
        let mut tire = Adhesion::default();
        (0..20000)
            .map(|_| {
                let loss = tire.advance(seed, wheel, 0.001);
                assert_eq!(loss, tire.advance(seed, wheel, 0.));
                assert!((0.0..=0.15).contains(&loss));
                loss
            })
            .collect::<Vec<_>>()
    };
    let run = trace(42, 0);
    assert_eq!(run, trace(42, 0));
    assert_ne!(run, trace(42, 1));
    assert_ne!(run, trace(43, 0));
    let mut events = 0;
    for pulse in run.split(|x| *x == 0.).filter(|x| !x.is_empty()) {
        assert!((30..=80).contains(&pulse.len()));
        events += 1;
    }
    assert!(events >= 4);
}
