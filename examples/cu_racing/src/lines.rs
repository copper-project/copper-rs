//! Display only. Pose history never enters the navigation graph.
use crate::car::{Car, HALF_TRACK, HEIGHT};
use bevy::{
    asset::RenderAssetUsages, camera::visibility::NoFrustumCulling, light::NotShadowCaster,
    mesh::Indices, prelude::*, render::render_resource::PrimitiveTopology,
};
use std::collections::VecDeque;

#[derive(Component, Default)]
pub struct Trail {
    samples: VecDeque<(Vec3, Vec3)>,
    hidden: bool,
}

pub fn setup(mut commands: Commands, mut materials: ResMut<Assets<StandardMaterial>>) {
    commands.spawn((
        Trail::default(),
        NoFrustumCulling,
        NotShadowCaster,
        Visibility::Hidden,
        Mesh3d::default(),
        MeshMaterial3d(materials.add(StandardMaterial {
            unlit: true,
            alpha_mode: AlphaMode::Blend,
            cull_mode: None,
            ..default()
        })),
    ));
}

impl Trail {
    fn record(&mut self, pose: &Transform) -> bool {
        // Follow the chassis across crests and through slides.
        let center = pose.transform_point(Vec3::Y * (0.018 - HEIGHT));
        if let Some((last, _)) = self.samples.back() {
            let distance = last.distance_squared(center);
            if distance < 0.08 * 0.08 {
                return false;
            }
            if distance > 1. {
                self.samples.clear();
            }
        }
        // Roughly one lap at 8 cm spacing.
        if self.samples.len() >= 4600 {
            self.samples.pop_front();
        }
        self.samples
            .push_back((center, pose.rotation * Vec3::X * HALF_TRACK));
        true
    }

    fn ribbon(&self) -> Mesh {
        let n = self.samples.len();
        let mut positions = Vec::with_capacity(n * 4);
        let mut colors = Vec::with_capacity(n * 4);
        let mut indices = Vec::with_capacity((n - 1) * 18);
        let tint = Color::srgb_u8(203, 166, 247).to_linear();
        for (i, &(center, side)) in self.samples.iter().enumerate() {
            // Feather both edges and brighten the last few meters.
            let fade = (i as f32 / (n - 1) as f32).sqrt();
            let recent = (1. - (n - 1 - i) as f32 / 60.).max(0.);
            let alpha = fade * (0.35 + 0.3 * recent);
            for (offset, opacity) in [(-1., 0.), (-0.72, alpha), (0.72, alpha), (1., 0.)] {
                positions.push((center + side * offset).to_array());
                colors.push([tint.red, tint.green, tint.blue, opacity]);
            }
            if i > 0 {
                let first = (i - 1) as u16 * 4;
                for j in first..first + 3 {
                    indices.extend([j, j + 1, j + 4, j + 4, j + 1, j + 5]);
                }
            }
        }
        Mesh::new(
            PrimitiveTopology::TriangleList,
            RenderAssetUsages::default(),
        )
        .with_inserted_attribute(Mesh::ATTRIBUTE_POSITION, positions)
        .with_inserted_attribute(Mesh::ATTRIBUTE_COLOR, colors)
        .with_inserted_indices(Indices::U16(indices))
    }
}

pub fn display(
    mut trail: Single<(&mut Trail, &mut Mesh3d, &mut Visibility)>,
    car: Single<&Transform, With<Car>>,
    keys: Res<ButtonInput<KeyCode>>,
    mut meshes: ResMut<Assets<Mesh>>,
) {
    let (trail, mesh, visibility) = &mut *trail;
    let toggle = keys.just_pressed(KeyCode::KeyL);
    if toggle {
        trail.hidden = !trail.hidden;
    }
    if [
        KeyCode::KeyR,
        KeyCode::Backspace,
        KeyCode::KeyP,
        KeyCode::KeyG,
    ]
    .into_iter()
    .any(|k| keys.just_pressed(k))
    {
        trail.samples.clear();
    }
    let moved = trail.record(&car);
    if trail.hidden || trail.samples.len() < 2 {
        visibility.set_if_neq(Visibility::Hidden);
        return;
    }
    if moved || toggle {
        let ribbon = trail.ribbon();
        if let Some(mut current) = meshes.get_mut(mesh.id()) {
            *current = ribbon;
        } else {
            mesh.0 = meshes.add(ribbon);
        }
        visibility.set_if_neq(Visibility::Inherited);
    }
}

#[test]
fn trail_starts_empty_and_breaks_at_recovery() {
    let mut trail = Trail::default();
    assert!(trail.samples.is_empty());
    assert!(trail.record(&Transform::IDENTITY));
    assert!(!trail.record(&Transform::IDENTITY));
    assert!(trail.record(&Transform::from_xyz(0., 0., -0.1)));
    let mesh = trail.ribbon();
    assert_eq!(mesh.count_vertices(), 8);
    assert_eq!(mesh.indices().unwrap().len(), 18);
    let Some(bevy::mesh::VertexAttributeValues::Float32x4(colors)) =
        mesh.attribute(Mesh::ATTRIBUTE_COLOR)
    else {
        panic!("missing ribbon colors");
    };
    assert!(colors[..4].iter().all(|v| v[3] == 0.));
    assert_eq!(colors[4][3], 0.);
    assert!(colors[5][3] > 0. && colors[5][3] < 1.);
    assert_eq!(colors[7][3], 0.);
    trail.record(&Transform::from_xyz(5., 0., 0.));
    assert_eq!(trail.samples.len(), 1);
}
