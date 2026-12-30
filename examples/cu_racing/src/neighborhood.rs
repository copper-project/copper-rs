//! Visual landmarks only. Keep props out of the suspension queries.
use crate::{laguna::STEP, track::Course};
use bevy::asset::RenderAssetUsages;
use bevy::mesh::Indices;
use bevy::prelude::*;
use bevy::render::render_resource::PrimitiveTopology;
use std::collections::HashMap;
use std::f32::consts::{FRAC_PI_2, PI};

const WHITE: u32 = 0xfff5dc;
const WOOD: u32 = 0x99552f;
const NAVY: u32 = 0x152638;
const BOARD: u32 = 0x11253b;
const REFLECTOR: u32 = 0xfffdf5;
const GLASS: u32 = 0x385671;

struct Scene<'a, 'w, 's> {
    commands: &'a mut Commands<'w, 's>,
    meshes: &'a mut Assets<Mesh>,
    materials: &'a mut Assets<StandardMaterial>,
    paint: HashMap<u32, Handle<StandardMaterial>>,
    cube: Handle<Mesh>,
    crown: Handle<Mesh>,
    origin: Vec3,
    rotation: Quat,
}

impl Scene<'_, '_, '_> {
    fn place(&mut self, origin: Vec3, yaw: f32) {
        self.origin = origin;
        self.rotation = Quat::from_rotation_y(yaw);
    }

    fn part(&mut self, mesh: Handle<Mesh>, color: u32, offset: Vec3, size: Vec3, tilt: f32) {
        let material = self.paint.entry(color).or_insert_with(|| {
            let [_, r, g, b] = color.to_be_bytes();
            self.materials.add(StandardMaterial {
                base_color: Color::srgb_u8(r, g, b),
                unlit: matches!(color, BOARD | REFLECTOR),
                perceptual_roughness: 0.88,
                ..default()
            })
        });
        self.commands.spawn((
            Mesh3d(mesh),
            MeshMaterial3d(material.clone()),
            Transform::from_translation(self.origin + self.rotation * offset)
                .with_rotation(self.rotation * Quat::from_rotation_z(tilt))
                .with_scale(size),
        ));
    }

    fn block(&mut self, color: u32, offset: [f32; 3], size: [f32; 3]) {
        self.part(self.cube.clone(), color, offset.into(), size.into(), 0.);
    }

    fn house(&mut self, i: usize) {
        let stucco = [0xf2cf9a, 0xb6cac1, 0xe6b49c, 0xf6e5bc, 0x9aafbf][i % 5];
        let roof = [0x99452c, 0x394252, 0x6d4431][i % 3];
        self.block(0xadb0a6, [0., -0.42, 0.], [8.4, 1.1, 6.4]);
        self.block(stucco, [0., 1.55, 0.], [8., 3., 6.]);
        // Stepped gable under the two overhanging eaves.
        for j in 0..16 {
            self.block(
                stucco,
                [0., 3.05 + j as f32 * 0.075, 0.],
                [8. - 0.5 * j as f32, 0.08, 6.],
            );
        }
        for side in [-1., 1.] {
            self.part(
                self.cube.clone(),
                roof,
                Vec3::new(side * 2.18, 3.58, 0.),
                Vec3::new(4.65, 0.18, 6.85),
                -side * 0.291,
            );
            for z in [-3.04, 3.04] {
                let x = side * 2.35;
                self.block(WHITE, [x, 1.62, z], [1.95, 1.48, 0.12]);
                for pane in [-0.45, 0.45] {
                    self.block(GLASS, [x + pane, 1.62, z * 1.025], [0.84, 1.29, 0.05]);
                }
                self.block(WHITE, [x, 1.77, z * 1.037], [1.91, 0.055, 0.05]);
            }
            for z in [-1.55, 1.55] {
                self.block(WHITE, [side * 4.03, 1.6, z], [0.1, 1.45, 1.56]);
                self.block(GLASS, [side * 4.1, 1.6, z], [0.06, 1.3, 1.4]);
            }
        }
        self.block(0xa66449, [2.6, 3.95, -1.8], [0.72, 1.9, 0.76]);
        self.block(WHITE, [2.6, 4.93, -1.8], [0.84, 0.12, 0.88]);
        self.block(WHITE, [0., 1.21, 3.04], [1.26, 2.35, 0.12]);
        self.block(
            [0x21555a, 0x972f25, WOOD][i % 3],
            [0., 1.19, 3.12],
            [1.08, 2.16, 0.06],
        );
        self.block(0xe7af46, [0.38, 1.09, 3.18], [0.09; 3]);
        self.block(0xc8bcb1, [0., 0.08, 3.65], [2., 0.18, 1.]);
        self.block(roof, [0., 2.58, 3.55], [2.15, 0.15, 1.3]);
        for side in [-1., 1.] {
            self.block(WHITE, [side * 0.9, 1.32, 4.05], [0.11, 2.5, 0.11]);
            self.block(0x527641, [side * 2.75, 0.32, 3.7], [3., 0.83, 0.85]);
        }
    }

    fn tree(&mut self, size: f32, i: usize) {
        self.block(
            0x604634,
            [0., size * 0.95, 0.],
            [0.28 * size, 3.4 * size, 0.28 * size],
        );
        let green = [0x427440, 0x6c913c, 0x39634a, 0x809645][i % 4];
        for (x, y, z, r) in [
            (0., 3.55, 0., 1.48),
            (-0.87, 2.76, 0.2, 1.04),
            (0.78, 2.86, -0.2, 1.17),
        ] {
            self.part(
                self.crown.clone(),
                green,
                Vec3::new(x, y, z) * size,
                Vec3::splat(r * size),
                0.,
            );
        }
    }

    fn patio(&mut self) {
        self.block(0xd9c7aa, [0., -0.08, 0.], [3.3, 0.15, 3.6]);
        self.block(WOOD, [0., 0.725, 0.], [0.95, 0.07, 1.75]);
        for x in [-0.39, 0.39] {
            for z in [-0.76, 0.76] {
                self.block(WOOD, [x, 0.35, z], [0.075, 0.7, 0.075]);
            }
        }
        for side in [-1., 1.] {
            let x = side * 0.82;
            self.block(0x227e83, [x, 0.435, 0.], [0.47, 0.06, 0.48]);
            self.block(0x227e83, [side * 1.03, 0.75, 0.], [0.055, 0.34, 0.48]);
            for dx in [-0.19, 0.19] {
                for z in [-0.19, 0.19] {
                    self.block(WOOD, [x + dx, 0.21, z], [0.04, 0.42, 0.04]);
                }
            }
        }
        self.block(0xe65634, [0., 0.79, 0.32], [0.21, 0.055, 0.28]);
        self.block(WHITE, [0., 0.82, 0.32], [0.2, 0.012, 0.27]);
        self.block(NAVY, [0., 1.23, 0.], [0.04, 2.46, 0.04]);
        let canopy = self.meshes.add(Cone::new(1.47, 0.48).mesh().resolution(12));
        self.part(canopy, 0xe35427, Vec3::Y * 2.32, Vec3::ONE, 0.);
    }

    fn boards(&mut self, course: &Course) {
        let mut distances = HashMap::new();
        let mut turns = HashMap::new();
        for (turn, steps, side, meters) in boards(course) {
            let section = course.road[steps];
            self.place(
                section.point(side * (crate::track::HALF_WIDTH + 0.5)),
                (-section.right.z).atan2(section.right.x),
            );
            self.block(NAVY, [0., 0.13, 0.], [0.045, 0.32, 0.045]);
            self.block(BOARD, [0., 0.37, 0.], [0.62, 0.36, 0.035]);
            self.block(REFLECTOR, [0., 0.308, 0.02], [0.596, 0.211, 0.012]);
            let distance = distances
                .entry(meters)
                .or_insert_with(|| self.meshes.add(lettering(&meters.to_string(), 0.17)));
            self.part(
                distance.clone(),
                BOARD,
                Vec3::new(0., 0.308, 0.028),
                Vec3::ONE,
                0.,
            );
            let number = turns
                .entry(turn)
                .or_insert_with(|| self.meshes.add(lettering(&format!("T{turn}"), 0.092)));
            self.part(
                number.clone(),
                REFLECTOR,
                Vec3::new(0., 0.48, 0.02),
                Vec3::ONE,
                0.,
            );
        }
    }
}

// Skip boards that would be in the preceding corner. The Corkscrew is
// signed as a single braking zone, with T8A immediately following T8.
fn boards(course: &Course) -> Vec<(usize, usize, f32, usize)> {
    let mut boards = Vec::new();
    let mut last = 0;
    for (i, &apex) in course.turns.iter().enumerate() {
        let gap = apex - last;
        last = apex;
        if i == 8 {
            continue;
        }
        let turn = if i > 8 { i } else { i + 1 };
        let outside = if matches!(turn, 3 | 4 | 7 | 10) {
            -1.
        } else {
            1.
        };
        for meters in [15, 10, 5] {
            let steps = (meters as f32 / STEP).round() as usize;
            if steps + 35 < gap {
                boards.push((turn, apex - steps, outside, meters));
            }
        }
    }
    boards
}

// Compact five-row lettering, facing local +Z. One mesh per distinct label.
fn lettering(text: &str, height: f32) -> Mesh {
    let mut points = Vec::new();
    let mut indices = Vec::new();
    let pitch = Vec2::new(height * 0.16, height / 5.);
    let mut x = 0.;
    for ch in text.chars() {
        let rows = match ch {
            '0' => [7, 5, 5, 5, 7],
            '1' => [2, 6, 2, 2, 7],
            '2' => [7, 1, 7, 4, 7],
            '3' => [7, 1, 7, 1, 7],
            '4' => [5, 5, 7, 1, 1],
            '5' => [7, 4, 7, 1, 7],
            '6' => [7, 4, 7, 5, 7],
            '7' => [7, 1, 2, 2, 2],
            '8' => [7, 5, 7, 5, 7],
            '9' => [7, 5, 7, 1, 7],
            'T' => [7, 2, 2, 2, 2],
            _ => unreachable!(),
        };
        let width = 3;
        for (row, bits) in rows.into_iter().enumerate() {
            for col in 0..width {
                if bits & (1 << (width - 1 - col)) == 0 {
                    continue;
                }
                let a = points.len() as u32;
                for (dx, dy) in [(0., 0.), (1., 0.), (0., 1.), (1., 1.)] {
                    points.push(Vec3::new(
                        x + pitch.x * (col as f32 + dx),
                        pitch.y * (1.5 - row as f32 + dy),
                        0.,
                    ));
                }
                indices.extend([a, a + 1, a + 2, a + 2, a + 1, a + 3]);
            }
        }
        x += pitch.x * (width + 1) as f32;
    }
    for p in &mut points {
        p.x -= 0.5 * (x - pitch.x);
    }
    Mesh::new(
        PrimitiveTopology::TriangleList,
        RenderAssetUsages::default(),
    )
    .with_inserted_attribute(Mesh::ATTRIBUTE_POSITION, points)
    .with_inserted_indices(Indices::U32(indices))
    .with_computed_normals()
}

// A low, rolling envelope beneath the raised course. The track itself
// remains the sole physical surface. Sample sparsely for background hills.
fn lawn(course: &Course) -> Mesh {
    let mut vertices = Vec::new();
    let mut indices = Vec::new();
    const WIDTH: u32 = 161;
    for z in 0..=140 {
        for x in 0..WIDTH {
            let p = Vec3::new(x as f32 - 120., 0., z as f32 - 80.);
            let h = course.road.iter().step_by(10).fold(-0.09f32, |h, s| {
                let d = (s.center - p).xz().length();
                h.max(s.center.y - 0.22 - 0.26 * d)
            });
            let i = vertices.len() as u32;
            vertices.push(p + Vec3::Y * h);
            if x > 0 && z > 0 {
                indices.extend([i - WIDTH - 1, i - 1, i - WIDTH, i - WIDTH, i - 1, i]);
            }
        }
    }
    Mesh::new(
        PrimitiveTopology::TriangleList,
        RenderAssetUsages::default(),
    )
    .with_inserted_attribute(Mesh::ATTRIBUTE_POSITION, vertices)
    .with_inserted_indices(Indices::U32(indices))
    .with_computed_normals()
}

pub fn spawn(
    commands: &mut Commands,
    meshes: &mut Assets<Mesh>,
    materials: &mut Assets<StandardMaterial>,
    course: &Course,
) {
    let cube = meshes.add(Cuboid::default());
    let crown = meshes.add(Sphere::new(1.).mesh().ico(1).unwrap());
    let mut scene = Scene {
        commands,
        meshes,
        materials,
        cube,
        crown,
        origin: Vec3::ZERO,
        rotation: Quat::IDENTITY,
        paint: HashMap::new(),
    };
    let grass = scene.meshes.add(lawn(course));
    scene.part(grass, 0x839b4f, Vec3::ZERO, Vec3::ONE, 0.);
    scene.block(0x839b4f, [0., -0.2, 0.], [450., 0.2, 450.]);
    scene.boards(course);
    scene.place(Vec3::new(-3.8, 0., -4.8), 0.);
    scene.patio();
    // Houses face local +Z. Leave the center of the hairpins clear.
    for (i, (x, y, z, yaw)) in [
        (8., 0., -3., -FRAC_PI_2),
        (8., 0., -16., -FRAC_PI_2),
        (6., 0., -29., -FRAC_PI_2),
        (-4., 0., -46., 0.),
        (-20., 0., -47., 0.),
        (-31., 0., -37., 0.),
        (-25., 0., -21., FRAC_PI_2),
        (-39., 0., -59., 0.),
        (-55., 0., -62., 0.),
        (-74., 0., -50., 0.),
        (-95., 0., -24., FRAC_PI_2),
        (-97., 0., -10., FRAC_PI_2),
        (-95., 0., 4., FRAC_PI_2),
        (-84., 0., 23., PI),
        (-63., 0., 43., PI),
        (-48., 0., 45., PI),
        (-33., 0., 38., PI),
        (-18., 0., 44., PI),
        (-3., 0., 46., PI),
        (5., 0., 24., -FRAC_PI_2),
        (8., 0., 10., -FRAC_PI_2),
        (-16., 0., 8., PI),
        (-30., 0., 6., PI),
        (-52., 0., 9., 0.),
        (-66., 0., -16., FRAC_PI_2),
    ]
    .into_iter()
    .enumerate()
    {
        scene.place(Vec3::new(x, y, z), yaw);
        scene.house(i);
        if i % 3 != 1 {
            for side in [-1., 1.] {
                for h in [0.3, 0.64] {
                    scene.block(WHITE, [side * 2.8, h, 5.2], [3.6, 0.09, 0.06]);
                }
                for j in 0..4 {
                    scene.block(
                        WHITE,
                        [side * (1. + j as f32 * 1.2), 0.35, 5.2],
                        [0.09, 0.93, 0.09],
                    );
                }
            }
        }
    }
    // Keep trees clear of every section, including the far side of tight S bends.
    for (i, s) in course.road.iter().step_by(53).enumerate() {
        let side = if i % 3 == 1 { -1. } else { 1. };
        let pos = s.point(side * (3.1 + 0.46 * (i % 5) as f32));
        if course
            .road
            .iter()
            .step_by(5)
            .any(|q| q.center.xz().distance(pos.xz()) < 2.9)
            || pos.xz().distance(Vec2::new(-3.8, -4.8)) < 3.
        {
            continue;
        }
        scene.place(pos - Vec3::Y * (pos.y.min(0.9)), i as f32);
        scene.tree(0.68 + 0.12 * (i % 6) as f32, i);
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn distance_boards_count_down_to_each_numbered_turn() {
        let course = crate::laguna::course();
        let mut last = [usize::MAX; 11];
        for (turn, index, _, meters) in boards(&course) {
            let apex = course.turns[if turn > 8 { turn } else { turn - 1 }];
            let length: f32 = course.road[index..=apex]
                .windows(2)
                .map(|p| p[0].center.distance(p[1].center))
                .sum();
            assert!(
                (length - meters as f32).abs() < 0.005,
                "T{turn} {meters} {length}"
            );
            assert!(meters < last[turn - 1]);
            last[turn - 1] = meters;
        }
        assert_eq!(last, [5; 11]);
    }
}
