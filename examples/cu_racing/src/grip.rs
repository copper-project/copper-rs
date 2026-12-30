//! Seeded pavement grip at suspension contact points.
use bevy::prelude::*;

#[derive(Resource, Default, Clone)]
pub struct Grip(pub Option<u32>);

impl std::str::FromStr for Grip {
    type Err = &'static str;

    fn from_str(value: &str) -> Result<Self, Self::Err> {
        if value == "dry" {
            return Ok(Self(None));
        }
        value
            .parse()
            .map(|seed| Self(Some(seed)))
            .map_err(|_| "expected dry or a u32 seed")
    }
}

/// Fixed footprints shared by the pavement renderer and suspension contacts.
#[derive(Component, Default)]
pub struct Patches {
    pub spots: Vec<Patch>,
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Patch {
    pub center: Vec2,
    pub bound: f32,
    to_unit_circle: Mat2,
    pub peak: f32,
}

impl Patch {
    pub fn new(center: Vec2, radii: Vec2, angle: f32, peak: f32) -> Self {
        Self {
            center,
            bound: radii.max_element(),
            to_unit_circle: Mat2::from_diagonal(radii.recip()) * Mat2::from_angle(-angle),
            peak,
        }
    }

    // The same unit circle drives the texture mask and tire contact.
    pub fn local(&self, point: Vec2) -> Vec2 {
        self.to_unit_circle * (point - self.center)
    }
}

impl Patches {
    pub fn loss(&self, point: Vec2) -> f32 {
        let mut loss = 0_f32;
        for spot in &self.spots {
            if point.distance_squared(spot.center) >= spot.bound * spot.bound {
                continue;
            }
            let d2 = spot.local(point).length_squared();
            if d2 < 1. {
                // Keep most of the footprint slippery and taper the outer rim.
                loss = loss.max(spot.peak * ((1. - d2) * 3.).min(1.));
            }
        }
        loss
    }
}

#[test]
fn rotated_patch_matches_both_radii() {
    let center = Vec2::new(2., -3.);
    let angle = 0.7;
    let patches = Patches {
        spots: vec![Patch::new(center, Vec2::new(0.4, 0.2), angle, 0.12)],
    };
    let axes = Mat2::from_angle(angle);
    assert_eq!(patches.loss(center + axes.x_axis * 0.3), 0.12);
    assert_eq!(patches.loss(center + axes.y_axis * 0.3), 0.);
    for edge in [axes.x_axis * 0.4, axes.y_axis * 0.2] {
        assert!(patches.loss(center + edge * 0.99) > 0.);
        assert_eq!(patches.loss(center + edge * 1.01), 0.);
    }
}
