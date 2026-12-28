//! Slash rolling chassis and removable F1TENTH electronics deck.
//! Drawing dimensions in millimeters relative to the sprung center of mass.
use crate::car::{Aerodynamics, BodyStyle, Car, chassis, mount};
use crate::drivetrain::RADIUS;
use bevy::prelude::*;
use std::f32::consts::{FRAC_PI_2, TAU};

#[derive(Component)]
pub struct BodyOption(BodyStyle);
#[derive(Component)]
pub struct Tire(usize);
#[derive(Component)]
pub struct Link {
    wheel: usize,
    start: Vec3,
    offset: Vec3,
    diameter: f32,
}

const BLACK: usize = 0;
const GRAPHITE: usize = 1;
const SILVER: usize = 2;
const BLUE: usize = 3;
const RED: usize = 4;
const GREEN: usize = 5;
const GOLD: usize = 6;
const RUBBER: usize = 7;
const GLASS: usize = 8;
const COLORS: [u32; 9] = [
    0x16181c, 0x40434a, 0xc9ced2, 0x1259ba, 0xd42922, 0x135b45, 0xe38a27, 0x252529, 0x142c40,
];

type Palette = [Handle<StandardMaterial>; 9];

// Batch static parts by finish once at startup.
#[derive(Default)]
struct Assembly([Option<Mesh>; 9]);

fn mm(x: f32, y: f32, z: f32) -> Vec3 {
    Vec3::new(x, y, z) * 0.001
}

fn rod(a: Vec3, b: Vec3, d: f32) -> Transform {
    Transform::from_translation((a + b) * 0.5)
        .with_rotation(Quat::from_rotation_arc(Vec3::Y, (b - a).normalize()))
        .with_scale(Vec3::new(d, a.distance(b), d))
}

impl Assembly {
    fn add(&mut self, finish: usize, mesh: Mesh, pose: Transform) {
        let part = mesh.transformed_by(pose);
        if let Some(batch) = &mut self.0[finish] {
            batch.merge(&part).expect("compatible solid meshes");
        } else {
            self.0[finish] = Some(part);
        }
    }
    fn block(&mut self, finish: usize, center: Vec3, size: Vec3) {
        self.add(
            finish,
            Cuboid::from_size(size).into(),
            Transform::from_translation(center),
        );
    }
    fn bar(&mut self, finish: usize, a: Vec3, b: Vec3, diameter: f32) {
        self.add(
            finish,
            Cylinder::new(0.5, 1.).mesh().resolution(12).build(),
            rod(a, b, diameter * 0.001),
        );
    }
    fn bake(
        self,
        meshes: &mut Assets<Mesh>,
        palette: &Palette,
    ) -> Vec<(Mesh3d, MeshMaterial3d<StandardMaterial>)> {
        self.0
            .into_iter()
            .zip(palette)
            .filter_map(|(mesh, color)| {
                mesh.map(|m| (Mesh3d(meshes.add(m)), MeshMaterial3d(color.clone())))
            })
            .collect()
    }
}

fn frame() -> Assembly {
    let mut a = Assembly::default();
    a.block(GRAPHITE, mm(0., -32., 5.), mm(134., 9., 230.));
    a.block(BLACK, mm(0., -25., 5.), mm(53., 14., 382.));
    a.bar(BLUE, mm(0., -12., -145.), mm(0., -12., 135.), 10.);
    // Battery, strap, servo, motor and gearbox.
    a.block(BLACK, mm(-38., -9., 5.), mm(49., 35., 163.));
    a.block(GRAPHITE, mm(-38., 10., 5.), mm(26., 4., 168.));
    a.block(BLUE, mm(34., -10., -67.), mm(28., 35., 45.));
    a.bar(BLUE, mm(34., -6., 42.), mm(34., -6., 118.), 39.);
    for z in [42., 54., 62., 70., 78., 114.] {
        a.bar(BLACK, mm(34., -6., z), mm(34., -6., z + 3.), 42.);
    }
    a.bar(SILVER, mm(4., -6., 119.), mm(4., -6., 136.), 47.);
    for side in [-1., 1.] {
        a.block(BLACK, mm(side * 68., -14., 5.), mm(5., 39., 183.));
        for z in [-83., 88.] {
            a.bar(SILVER, mm(side * 61., -13., z), mm(side * 61., 32., z), 6.);
        }
        for front in [true, false] {
            let z = mount(if front { 0 } else { 2 }).z * 1000.;
            let end = if front { -263. } else { 284. };
            let width = if front { 87. } else { 80. };
            a.bar(BLACK, mm(0., -18., end), mm(side * width, -18., end), 10.);
            a.bar(
                BLACK,
                mm(side * width, -18., end),
                mm(side * 22., -24., z),
                7.,
            );
            a.bar(
                GRAPHITE,
                mm(side * 13., -20., z),
                mm(side * 34., -18., end),
                8.,
            );
            a.bar(BLACK, mm(side * 16., -18., z), mm(side * 46., 40., z), 10.);
            a.bar(SILVER, mm(side * 46., 40., z), mm(0., 40., z), 6.);
            a.block(BLACK, mm(side * 11., -10., z), mm(22., 42., 50.));
            a.block(GRAPHITE, mm(side * 53., 45., z), mm(20., 7., 26.));
            a.bar(SILVER, mm(side * 53., 46., z), mm(side * 53., 50., z), 6.);
        }
    }
    a
}

fn electronics() -> Assembly {
    let mut a = Assembly::default();
    a.block(GRAPHITE, mm(0., 35., 0.), mm(157., 6., 294.));
    for x in [-61., 61.] {
        a.block(GOLD, mm(x, 38., 0.), mm(3., 1., 270.));
        for z in [-83., 88.] {
            a.bar(SILVER, mm(x, 38., z), mm(x, 41., z), 7.);
        }
    }
    // Front Hokuyo scan window, Jetson carrier with fan, power board and VESC.
    a.block(BLACK, mm(0., 54., -113.), mm(60., 32., 60.));
    a.bar(GLASS, mm(0., 70., -113.), mm(0., 95., -113.), 59.);
    a.bar(BLACK, mm(0., 95., -113.), mm(0., 101., -113.), 61.);
    a.block(GOLD, mm(0., 102., -113.), mm(32., 2., 5.));
    for x in [-43., 43.] {
        for z in [-60., 12.] {
            a.bar(SILVER, mm(x, 38., z), mm(x, 63., z), 5.);
        }
    }
    a.block(GREEN, mm(0., 64., -24.), mm(100., 3., 85.));
    a.block(BLACK, mm(0., 73., -24.), mm(67., 16., 62.));
    for x in [-43., 43.] {
        for z in [-46., -25., -4.] {
            a.block(SILVER, mm(x, 72., z), mm(14., 14., 16.));
        }
    }
    a.bar(GRAPHITE, mm(0., 81., -24.), mm(0., 85., -24.), 52.);
    for i in 0..9 {
        let q = Quat::from_rotation_y(TAU * i as f32 / 9.);
        a.bar(
            BLACK,
            mm(0., 86., -24.) + q * mm(5., 0., 0.),
            mm(0., 86., -24.) + q * mm(21., 0., 8.),
            6.,
        );
    }
    a.bar(SILVER, mm(0., 86., -24.), mm(0., 90., -24.), 13.);
    a.block(GREEN, mm(-32., 53., 70.), mm(57., 4., 78.));
    for i in 0..4 {
        a.block(
            BLACK,
            mm(-44., 59., 47. + i as f32 * 15.),
            mm(20., 10., 10.),
        );
    }
    a.block(BLACK, mm(34., 50., 78.), mm(56., 24., 88.));
    for i in 0..10 {
        a.block(SILVER, mm(12. + i as f32 * 5., 65., 78.), mm(2., 6., 78.));
    }
    for (i, finish) in [RED, BLUE, GOLD].into_iter().enumerate() {
        let x = 18. + i as f32 * 11.;
        a.bar(finish, mm(x, 56., 120.), mm(x, 69., 141.), 4.);
        a.bar(finish, mm(x, 69., 141.), mm(x, 3., 148.), 4.);
    }
    for side in [-1., 1.] {
        a.bar(
            BLACK,
            mm(side * 63., 38., 122.),
            mm(side * 75., 140., 131.),
            5.,
        );
        a.bar(
            GOLD,
            mm(side * 63., 38., 122.),
            mm(side * 64., 51., 123.),
            9.,
        );
    }
    a
}

fn tire() -> Assembly {
    let mut a = Assembly::default();
    let r = RADIUS * 1000.;
    a.bar(RUBBER, mm(0., -24., 0.), mm(0., 24., 0.), 2. * r - 4.);
    a.bar(BLACK, mm(0., -25., 0.), mm(0., 25., 0.), 83.);
    a.bar(BLACK, mm(0., -26., 0.), mm(0., 26., 0.), 63.);
    a.bar(SILVER, mm(0., -28., 0.), mm(0., 28., 0.), 14.);
    for i in 0..30 {
        let q = Quat::from_rotation_y(i as f32 * TAU / 30.);
        for side in [-1., 1.] {
            a.add(
                BLACK,
                Cuboid::new(0.008, 0.022, 0.003).into(),
                Transform::from_translation(q * mm(0., side * 12., r - 1.5))
                    .with_rotation(q * Quat::from_rotation_z(side * 0.32)),
            );
            if i % 6 == 0 {
                a.bar(
                    GRAPHITE,
                    mm(0., side * 26., 0.),
                    q * mm(0., side * 26., 29.),
                    6.,
                );
            }
        }
    }
    a
}

pub fn spawn(
    mut commands: Commands,
    mut images: ResMut<Assets<Image>>,
    mut meshes: ResMut<Assets<Mesh>>,
    mut materials: ResMut<Assets<StandardMaterial>>,
    track: Res<crate::track::Track>,
) {
    let palette = COLORS.map(|rgb| {
        materials.add(StandardMaterial {
            base_color: Color::srgb_u8((rgb >> 16) as u8, (rgb >> 8) as u8, rgb as u8),
            perceptual_roughness: if rgb == COLORS[GLASS] { 0.15 } else { 0.66 },
            metallic: if rgb == COLORS[SILVER] { 0.45 } else { 0. },
            ..default()
        })
    });
    let mut shell = crate::shell::bake(&mut meshes, &mut images, &mut materials);
    let mut details = Assembly::default();
    for side in [-1., 1.] {
        details.block(RED, mm(side * 106., 17., 287.), mm(38., 16., 4.));
        details.block(SILVER, mm(side * 106., 15., 290.), mm(26., 3., 1.));
        details.bar(
            BLACK,
            mm(side * 40., -16., -262.),
            mm(side * 32., 19., -259.),
            6.,
        );
        details.bar(BLACK, mm(side * 32., 19., -259.), mm(0., 19., -259.), 6.);
        details.bar(
            BLACK,
            mm(side * 64., 55., 260.),
            mm(side * 65., 102., 145.),
            6.,
        );
        details.block(BLACK, mm(side * 63., 126., 52.), mm(8., 6., 62.));
    }
    for i in -4..=4 {
        let x = i as f32 * 12.;
        details.bar(BLACK, mm(x, 65., 172.), mm(x, 58., 284.), 4.);
    }
    details.block(BLACK, mm(0., 16., 288.), mm(109., 21., 4.));
    details.block(GRAPHITE, mm(0., 37., 287.), mm(260., 5., 8.));
    shell.extend(details.bake(&mut meshes, &palette));
    let frame = frame().bake(&mut meshes, &palette);
    let deck = electronics().bake(&mut meshes, &palette);
    let tire = tire().bake(&mut meshes, &palette);
    let rod_mesh = meshes.add(Cylinder::new(0.5, 1.));
    commands
        .spawn((chassis(), Visibility::default()))
        .insert(Transform::from_translation(track.start()))
        .with_children(|parent| {
            for part in frame {
                parent.spawn(part);
            }
            for (index, parts, visible) in [
                (BodyStyle::Shell, shell, Visibility::Inherited),
                (BodyStyle::Deck, deck, Visibility::Hidden),
            ] {
                parent
                    .spawn((BodyOption(index), visible, Transform::default()))
                    .with_children(|root| {
                        for part in parts {
                            root.spawn(part);
                        }
                    });
            }
            for i in 0..4 {
                parent
                    .spawn((Tire(i), Visibility::default(), Transform::default()))
                    .with_children(|hub| {
                        for part in &tire {
                            hub.spawn(part.clone());
                        }
                    });
                let m = mount(i);
                let s = m.x.signum();
                for (x, y, z, diameter, finish) in [
                    (22., -26., -17., 8., BLACK),
                    (22., -26., 17., 8., BLACK),
                    (26., 0., 0., 4., SILVER),
                    (46., 40., 0., 12., SILVER),
                ] {
                    parent.spawn((
                        Link {
                            wheel: i,
                            start: mm(s * x, y, z).with_z(m.z + z * 0.001),
                            offset: mm(-s * 33., 0., 0.),
                            diameter: diameter * 0.001,
                        },
                        Mesh3d(rod_mesh.clone()),
                        MeshMaterial3d(palette[finish].clone()),
                    ));
                }
            }
        });
}

pub fn animate(
    car: Single<&Car>,
    mut tires: Query<(&Tire, &mut Transform)>,
    mut links: Query<(&Link, &mut Transform), Without<Tire>>,
) {
    let hub = |i: usize| mount(i) + Vec3::Y * (RADIUS - car.wheels[i].travel);
    for (tire, mut pose) in &mut tires {
        let wheel = car.wheels[tire.0];
        pose.translation = hub(tire.0);
        pose.rotation = Quat::from_rotation_y(wheel.steer)
            * Quat::from_rotation_x(-wheel.spin)
            * Quat::from_rotation_z(FRAC_PI_2);
    }
    for (link, mut pose) in &mut links {
        *pose = rod(link.start, hub(link.wheel) + link.offset, link.diameter);
    }
}

pub fn select_body(
    keys: Res<ButtonInput<KeyCode>>,
    mut aero: ResMut<Aerodynamics>,
    mut bodies: Query<(&BodyOption, &mut Visibility)>,
) {
    if keys.just_pressed(KeyCode::KeyV) {
        aero.style = match aero.style {
            BodyStyle::Shell => BodyStyle::Deck,
            BodyStyle::Deck => BodyStyle::Bare,
            BodyStyle::Bare => BodyStyle::Shell,
        };
        for (body, mut visibility) in &mut bodies {
            *visibility = if body.0 == aero.style {
                Visibility::Inherited
            } else {
                Visibility::Hidden
            };
        }
    }
}
