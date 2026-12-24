use super::{
    Drone, Fleet,
    rotors::{Blade, Blur, HUBS, Motors},
    viewer::FOV,
};
use bevy::{core_pipeline::tonemapping::Tonemapping, post_process::bloom::Bloom, prelude::*};

#[derive(Component)]
pub struct Lamp;

fn emissive(light: super::flight::Light) -> LinearRgba {
    let [r, g, b] = light.0;
    LinearRgba::rgb(r, g, b)
}

pub fn recolor(
    fleet: NonSend<Fleet>,
    mut materials: ResMut<Assets<StandardMaterial>>,
    drones: Query<&Drone>,
    lamps: Query<(&ChildOf, &MeshMaterial3d<StandardMaterial>), With<Lamp>>,
) {
    for (parent, handle) in &lamps {
        let Ok(drone) = drones.get(parent.parent()) else {
            continue;
        };
        let color = emissive(fleet.lights[drone.0]);
        if materials
            .get(handle)
            .is_some_and(|mat| mat.emissive != color)
        {
            materials.get_mut(handle).unwrap().emissive = color;
        }
    }
}

#[derive(Component)]
pub struct Airframe;

pub fn setup(
    fleet: NonSend<Fleet>,
    mut commands: Commands,
    mut meshes: ResMut<Assets<Mesh>>,
    mut materials: ResMut<Assets<StandardMaterial>>,
) {
    commands.spawn((
        Camera3d::default(),
        Projection::Perspective(PerspectiveProjection {
            fov: FOV,
            near: 0.02,
            ..default()
        }),
        Tonemapping::TonyMcMapface,
        Bloom {
            intensity: 0.28,
            ..Bloom::NATURAL
        },
    ));
    commands.spawn((
        DirectionalLight {
            color: Color::srgb(0.8, 0.88, 1.),
            illuminance: 4500.,
            ..default()
        },
        Transform::from_xyz(-3., 5., 3.).looking_at(Vec3::ZERO, Vec3::Y),
    ));
    sky(&mut commands, &mut meshes, &mut materials);
    crate::valley::spawn(&mut commands, &mut meshes, &mut materials);

    let bulb = meshes.add(Sphere::new(1.).mesh().ico(2).unwrap());
    let cube = meshes.add(Cuboid::default());
    let cylinder = meshes.add(Cylinder::new(0.5, 1.));
    let shell = materials.add(Color::srgb(0.77, 0.84, 0.93));
    let graphite = materials.add(Color::srgb(0.12, 0.16, 0.22));
    let metal = materials.add(Color::srgb(0.38, 0.44, 0.52));
    let rotor = materials.add(StandardMaterial {
        base_color: Color::srgba(0.55, 0.69, 0.86, 0.28),
        alpha_mode: AlphaMode::Blend,
        ..default()
    });

    #[cfg(not(target_arch = "wasm32"))]
    let mut rng = rand::make_rng();
    #[cfg(target_arch = "wasm32")]
    let mut rng = <rand::rngs::SmallRng as rand::SeedableRng>::seed_from_u64(42);
    for (id, &light) in fleet.lights.iter().enumerate() {
        commands
            .spawn((
                Drone(id),
                Motors::parked(&mut rng),
                Transform::default(),
                Visibility::default(),
            ))
            .with_children(|parent| {
                let drone = parent.target_entity();
                parent.spawn((
                    Lamp,
                    Mesh3d(bulb.clone()),
                    MeshMaterial3d(materials.add(StandardMaterial {
                        emissive: emissive(light),
                        base_color: Color::BLACK,
                        ..default()
                    })),
                    Transform::from_xyz(0., -0.054, 0.),
                ));
                parent
                    .spawn((Airframe, Transform::default(), Visibility::Hidden))
                    .with_children(|body| {
                        let mut part = |mesh: &Handle<Mesh>,
                                        mat: &Handle<StandardMaterial>,
                                        at: Vec3,
                                        size: Vec3,
                                        yaw: f32| {
                            body.spawn((
                                Mesh3d(mesh.clone()),
                                MeshMaterial3d(mat.clone()),
                                Transform::from_translation(at)
                                    .with_scale(size)
                                    .with_rotation(Quat::from_rotation_y(yaw)),
                            ));
                        };
                        part(
                            &cylinder,
                            &graphite,
                            Vec3::ZERO,
                            Vec3::new(0.128, 0.05, 0.128),
                            0.,
                        );
                        part(
                            &cylinder,
                            &shell,
                            Vec3::Y * 0.034,
                            Vec3::new(0.12, 0.023, 0.12),
                            0.,
                        );
                        part(
                            &cube,
                            &metal,
                            Vec3::Y * 0.051,
                            Vec3::new(0.055, 0.012, 0.065),
                            0.,
                        );
                        for side in [-1., 1.] {
                            part(
                                &cube,
                                &graphite,
                                Vec3::ZERO,
                                Vec3::new(0.34, 0.015, 0.019),
                                side * std::f32::consts::FRAC_PI_4,
                            );
                        }
                        for hub in HUBS {
                            part(&cylinder, &metal, hub, Vec3::new(0.034, 0.04, 0.034), 0.);
                            part(
                                &cylinder,
                                &graphite,
                                hub + Vec3::Y * 0.026,
                                Vec3::new(0.018, 0.02, 0.018),
                                0.,
                            );
                        }
                        for (i, hub) in HUBS.into_iter().enumerate() {
                            body.spawn((
                                Blur(drone, i),
                                Mesh3d(cylinder.clone()),
                                MeshMaterial3d(rotor.clone()),
                                Visibility::Hidden,
                                Transform::from_translation(hub + Vec3::Y * 0.028)
                                    .with_scale(Vec3::new(0.2, 0.002, 0.2)),
                            ));
                            body.spawn((
                                Blade(drone, i),
                                Mesh3d(cube.clone()),
                                MeshMaterial3d(metal.clone()),
                                Transform::from_translation(hub + Vec3::Y * 0.030)
                                    .with_scale(Vec3::new(0.196, 0.001, 0.016)),
                            ));
                        }
                    });
            });
    }
}

pub fn detail(
    camera: Single<&Transform, (With<Camera3d>, Without<Lamp>)>,
    drones: Query<&Transform, (With<Drone>, Without<Lamp>)>,
    mut lamps: Query<(&ChildOf, &mut Transform), With<Lamp>>,
    mut frames: Query<(&ChildOf, &mut Visibility), With<Airframe>>,
) {
    let distance = |parent: &ChildOf| {
        drones
            .get(parent.parent())
            .unwrap()
            .translation
            .distance(camera.translation)
    };
    for (parent, mut lamp) in &mut lamps {
        // Give distant lights a minimum angular diameter.
        lamp.scale = Vec3::splat((distance(parent) * 0.003).max(0.046));
    }
    for (parent, mut visibility) in &mut frames {
        visibility.set_if_neq(if distance(parent) < 16. {
            Visibility::Inherited
        } else {
            Visibility::Hidden
        });
    }
}

fn sky(
    commands: &mut Commands,
    meshes: &mut Assets<Mesh>,
    materials: &mut Assets<StandardMaterial>,
) {
    let mut dome = Sphere::new(600.).mesh().uv(64, 64);
    let colors: Vec<_> = dome
        .attribute(Mesh::ATTRIBUTE_POSITION)
        .unwrap()
        .as_float3()
        .unwrap()
        .iter()
        .map(|p| {
            let t = (0.45 - p[1] / 300.).clamp(0., 1.).powi(3);
            [0.001 + 0.05 * t, 0.002 + 0.067 * t, 0.009 + 0.14 * t, 1.]
        })
        .collect();
    dome.insert_attribute(Mesh::ATTRIBUTE_COLOR, colors);
    commands.spawn((
        Mesh3d(meshes.add(dome)),
        MeshMaterial3d(materials.add(StandardMaterial {
            unlit: true,
            cull_mode: None,
            ..default()
        })),
    ));
    let star = meshes.add(Sphere::new(1.).mesh().ico(0).unwrap());
    let glint = materials.add(StandardMaterial {
        base_color: Color::srgb(0.47, 0.59, 0.78),
        unlit: true,
        ..default()
    });
    let mut seed = 42_u32;
    let mut random = || {
        seed = seed.wrapping_mul(1664525).wrapping_add(1013904223);
        seed as f32 / u32::MAX as f32
    };
    for _ in 0..2200 {
        let y = random() * 2. - 1.;
        let r = (1. - y * y).sqrt();
        let (s, c) = (random() * std::f32::consts::TAU).sin_cos();
        commands.spawn((
            Mesh3d(star.clone()),
            MeshMaterial3d(glint.clone()),
            Transform::from_translation(Vec3::new(r * c, y, r * s) * 500.)
                .with_scale(Vec3::splat(0.14 + 0.35 * random().powi(3))),
        ));
    }
}

/// Visual debris only. The controller and avoidance stop at the failure tick.
#[derive(Component, Default)]
pub struct Falling(u32);

impl Falling {
    pub fn pose(&self, body: &super::Body, id: usize) -> Transform {
        let t = self.0 as f32 / super::flight::HZ as f32;
        let axis = Vec3::new(1., 0.3, (id as f32).cos()).normalize();
        Transform::from_translation(body.position + body.velocity * t - Vec3::Y * (4.905 * t * t))
            .with_rotation(
                Quat::from_axis_angle(axis, t * (3. + (id % 5) as f32 * 0.5)) * body.rotation,
            )
    }
}

pub fn fall(mut commands: Commands, mut drops: Query<(Entity, &mut Falling)>) {
    for (entity, mut drop) in &mut drops {
        drop.0 += 1;
        if drop.0 >= super::flight::HZ * 2 {
            commands.entity(entity).despawn();
        }
    }
}
