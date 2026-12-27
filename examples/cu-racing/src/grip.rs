//! Fixed patches of low adhesion in world coordinates. No per-tick RNG.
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

    pub fn loss(&self, point: Vec3) -> f32 {
        let Some(seed) = self.0 else {
            return 0.;
        };
        // One in five lattice nodes carries a 5–15% loss. Smoothstep
        // blends adjacent nodes so all tires see the same continuous road.
        let p = point.xz() / 1.5;
        let cell = p.floor();
        let fraction = p - cell;
        let blend = fraction * fraction * (Vec2::splat(3.) - 2. * fraction);
        let node = |x: i32, z: i32| {
            // SplitMix64 finalizer on signed lattice coordinates and seed.
            let key = ((x as u32 as u64) << 32) | z as u32 as u64;
            let mut h = key ^ (u64::from(seed) + 1).wrapping_mul(0x9e3779b97f4a7c15);
            h = (h ^ (h >> 30)).wrapping_mul(0xbf58476d1ce4e5b9);
            h = (h ^ (h >> 27)).wrapping_mul(0x94d049bb133111eb);
            h ^= h >> 31;
            if h.is_multiple_of(5) {
                0.05 + 0.10 * ((h >> 40) as f32 / 16_777_216.)
            } else {
                0.
            }
        };
        let [x, z] = cell.as_ivec2().to_array();
        let row = |j| node(x, j).lerp(node(x + 1, j), blend.x);
        row(z).lerp(row(z + 1), blend.y)
    }
}

#[test]
fn surface_is_bounded_continuous_and_independent_of_contact_order() {
    let road = Grip(Some(42));
    let mut peak = 0_f32;
    let mut changed = false;
    for i in -200..200 {
        let p = Vec3::new(i as f32 * 0.1, 1., -0.3);
        let loss = road.loss(p);
        assert!((0.0..=0.15).contains(&loss));
        assert_eq!(Grip::default().loss(p), 0.);
        changed |= Grip(Some(43)).loss(p) != loss;
        assert!((road.loss(p + Vec3::X * 0.001) - loss).abs() < 0.0005);
        assert_eq!(loss, road.loss(p.with_y(9.)));
        peak = peak.max(loss);
    }
    assert!(changed && peak > 0.07);
}
