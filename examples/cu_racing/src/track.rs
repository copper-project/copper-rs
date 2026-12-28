//! Laguna Seca and the headless crest fixture. Each section supplies both the road mesh and tire surface.
use crate::car::Grass;
use avian3d::prelude::*;
use bevy::asset::RenderAssetUsages;
use bevy::mesh::Indices;
use bevy::prelude::*;
use bevy::render::render_resource::PrimitiveTopology;
use std::f32::consts::PI;
#[cfg(test)]
use std::f32::consts::TAU;

// Extra passing room for the wide RC truck. Distances are from the centerline.
pub const HALF_WIDTH: f32 = 1.0;

#[derive(Debug, Clone, Copy, serde::Serialize, serde::Deserialize)]
pub struct Section {
    pub center: Vec3,
    pub(crate) right: Vec3,
}

impl Section {
    pub(crate) fn point(self, offset: f32) -> Vec3 {
        self.center + self.right * offset
    }
}

#[cfg(test)]
pub fn circuit() -> Vec<Section> {
    let mut road = Vec::new();
    // Begin 6 m behind the grid. The first 24 m are flat.
    for i in 0..240 {
        road.push(Section {
            center: Vec3::new(0., 0., 6. - i as f32 * 0.1),
            right: Vec3::X,
        });
    }
    // Integrate a symmetric left-right at constant 3D arc step. Zero grade
    // at both joins. Only the length and drop come from the design brief.
    let mut center = Vec3::new(0., 0., -18.);
    for i in 0..140 {
        let t = i as f32 / 140.;
        let yaw = |t: f32| Quat::from_rotation_y(0.53 * (TAU * t).sin());
        road.push(Section {
            center,
            right: yaw(t) * Vec3::X,
        });
        let y = 0.9 * ((PI * (t + 1. / 140.)).cos() - 1.);
        let ds: f32 = 13.72 / 140.;
        center += yaw(t + 0.5 / 140.) * Vec3::NEG_Z * (ds * ds - (y - center.y).powi(2)).sqrt();
        center.y = y;
    }
    for i in 0..100 {
        road.push(Section {
            center: center - Vec3::Z * i as f32 * 0.1,
            right: Vec3::X,
        });
    }
    let end = center.z - 10.;
    let hairpin = |z, y, angle: f32| {
        let right = Quat::from_rotation_y(-angle) * Vec3::X;
        Section {
            center: Vec3::new(5., y, z) - 5. * right,
            right,
        }
    };
    for i in 0..160 {
        road.push(hairpin(end, -1.8, PI * i as f32 / 160.));
    }
    for i in 0..480 {
        let t = i as f32 / 480.;
        road.push(Section {
            center: Vec3::new(10., -0.9 * (1. + (PI * t).cos()), end + (6. - end) * t),
            right: Vec3::NEG_X,
        });
    }
    for i in 0..160 {
        road.push(hairpin(6., 0., PI + PI * i as f32 / 160.));
    }
    road
}

// Signed turn measured over about a meter. A positive value turns right.
fn bend(road: &[Section], i: usize) -> f32 {
    let ahead = road[(i + 5) % road.len()].right;
    let behind = road[(i + road.len() - 5) % road.len()].right;
    ahead.cross(behind).y
}

// Taper only the inside grass where a two-meter offset would fold
// back on itself. Keep the full asphalt width through every turn.
pub(crate) fn runoff_offset(road: &[Section], i: usize, side: f32, outer: f32) -> f32 {
    let tightness = ((side * bend(road, i) - 0.25) / 0.10).clamp(0., 1.);
    side * outer.lerp(1.65, tightness)
}

pub(crate) fn inside_curb(road: &[Section], i: usize, side: f32) -> bool {
    bend(road, i) * side > 0.065
}

pub(crate) fn curb(road: &[Section], i: usize, side: f32) -> bool {
    let turn = bend(road, i) * side;
    // Inside the bend, then outside for about 3 m after unwinding.
    inside_curb(road, i, side)
        || (turn.abs() < 0.045 && bend(road, (i + road.len() - 32) % road.len()) * side < -0.065)
}

fn edge_height(road: &[Section], i: usize, side: f32) -> f32 {
    if !curb(road, i, side) || !curb(road, (i + road.len() - 1) % road.len(), side) {
        return 0.;
    }
    if i.is_multiple_of(2) { 0.008 } else { 0.004 }
}

#[derive(Default)]
struct Strip {
    vertices: Vec<Vec3>,
    faces: Vec<[u32; 3]>,
}

impl Strip {
    fn quad(&mut self, points: [Vec3; 4]) {
        let a = self.vertices.len() as u32;
        self.vertices.extend(points);
        self.faces
            .extend([[a, a + 1, a + 2], [a + 2, a + 1, a + 3]]);
    }
}

// Same surface as dry asphalt, far enough from the course that the
// suspension rays cannot hit both. The painted rings have no colliders.
pub const PAD: Vec3 = Vec3::new(40., 0., -10.);

fn skidpad(
    commands: &mut Commands,
    meshes: &mut Assets<Mesh>,
    materials: &mut Assets<StandardMaterial>,
    asphalt: Color,
    white: Color,
) {
    commands.spawn((
        RigidBody::Static,
        Collider::cuboid(50., 0.2, 50.),
        Mesh3d(meshes.add(Cuboid::new(50., 0.2, 50.))),
        MeshMaterial3d(materials.add(asphalt)),
        Transform::from_translation(PAD - Vec3::Y * 0.1),
    ));
    let paint = materials.add(white);
    let copper = materials.add(Color::srgb_u8(239, 114, 32));
    for radius in [1., 2., 5., 10., 15., 20.] {
        commands.spawn((
            Mesh3d(
                meshes.add(
                    Annulus::new(radius - 0.02, radius + 0.02)
                        .mesh()
                        .resolution(256),
                ),
            ),
            MeshMaterial3d(if radius == 5. {
                copper.clone()
            } else {
                paint.clone()
            }),
            Transform::from_translation(PAD + Vec3::Y * 0.002)
                .with_rotation(Quat::from_rotation_x(-PI * 0.5)),
        ));
    }
    let tick = meshes.add(Cuboid::new(0.2, 0.004, 0.04));
    for i in 0..4 {
        let rotation = Quat::from_rotation_y(i as f32 * PI * 0.5);
        for distance in 1..25 {
            commands.spawn((
                Mesh3d(tick.clone()),
                MeshMaterial3d(paint.clone()),
                Transform::from_translation(
                    PAD + rotation * Vec3::NEG_Z * distance as f32 + Vec3::Y * 0.002,
                )
                .with_rotation(rotation),
            ));
        }
    }
}

pub fn spawn(
    mut commands: Commands,
    mut meshes: ResMut<Assets<Mesh>>,
    mut materials: ResMut<Assets<StandardMaterial>>,
) {
    let course = crate::laguna::course();
    crate::neighborhood::spawn(&mut commands, &mut meshes, &mut materials, &course);
    surface(
        commands.reborrow(),
        &mut meshes,
        &mut materials,
        &course.road,
        HALF_WIDTH,
        HALF_WIDTH + 1.,
    );
    let walls = borders(&course.road);
    let mesh = Mesh::new(
        PrimitiveTopology::TriangleList,
        RenderAssetUsages::default(),
    )
    .with_inserted_attribute(Mesh::ATTRIBUTE_POSITION, walls.vertices.clone())
    .with_inserted_indices(Indices::U32(walls.faces.clone().into_flattened()))
    .with_computed_normals();
    commands.spawn((
        RigidBody::Static,
        CollisionLayers::new(0b10, LayerMask::ALL),
        Collider::trimesh(walls.vertices, walls.faces),
        Mesh3d(meshes.add(mesh)),
        MeshMaterial3d(materials.add(StandardMaterial {
            base_color: Color::srgba(0.35, 0.8, 1., 0.26),
            alpha_mode: AlphaMode::Blend,
            double_sided: true,
            cull_mode: None,
            ..default()
        })),
        bevy::light::NotShadowCaster,
    ));
    commands.insert_resource(course);
}

#[cfg(test)]
pub fn spawn_fixture(
    commands: Commands,
    mut meshes: ResMut<Assets<Mesh>>,
    mut materials: ResMut<Assets<StandardMaterial>>,
) {
    surface(commands, &mut meshes, &mut materials, &circuit(), 1.2, 4.);
}

fn surface(
    mut commands: Commands,
    meshes: &mut Assets<Mesh>,
    materials: &mut Assets<StandardMaterial>,
    road: &[Section],
    half: f32,
    runoff: f32,
) {
    let asphalt = Color::srgb_u8(62, 68, 77);
    let grass = Color::srgb_u8(106, 133, 75);
    let white = Color::srgb_u8(244, 240, 219);
    skidpad(&mut commands, meshes, materials, asphalt, white);
    let red = Color::srgb_u8(211, 51, 37);
    let mut embankment = Strip::default();
    let [mut pavement, mut paint, mut turf, mut stripes] =
        std::array::from_fn(|_| Strip::default());
    for (i, section) in road.iter().enumerate() {
        let j = (i + 1) % road.len();
        let next = road[j];
        // A single diagonal across the width gives the centerline the
        // inside edge's much steeper grade in the Corkscrew.
        let lanes = std::array::from_fn::<_, 9, _>(|k| half * (k as f32 - 4.) / 4.);
        for lane in lanes.windows(2) {
            pavement.quad([
                section.point(lane[0]),
                section.point(lane[1]),
                next.point(lane[0]),
                next.point(lane[1]),
            ]);
        }
        for side in [-1., 1.] {
            let raised = curb(road, i, side);
            // Each cross section is shared by adjacent bands and longitudinal segments.
            let edge = |k: usize| {
                let mut points = [
                    side * half,
                    side * (half + 0.04),
                    side * (half + 0.12),
                    side * (half + 0.2),
                    runoff_offset(road, k, side, runoff),
                ]
                .map(|x| road[k].point(x));
                points[2].y += edge_height(road, k, side);
                points
            };
            let start = edge(i);
            let end = edge(j);
            let band = |k: usize, strip: &mut Strip| {
                let (l, r) = if side < 0. { (k + 1, k) } else { (k, k + 1) };
                strip.quad([start[l], start[r], end[l], end[r]]);
            };
            band(0, &mut paint);
            let shoulder = if !raised {
                &mut turf
            } else if (i / 4).is_multiple_of(2) {
                &mut stripes
            } else {
                &mut paint
            };
            band(1, shoulder);
            band(2, shoulder);
            band(3, &mut turf);
            let a = start[4];
            let b = end[4];
            let down = Vec3::Y * 1.25;
            if side > 0. {
                embankment.quad([a, a - down, b, b - down]);
            } else {
                embankment.quad([a - down, a, b - down, b]);
            }
        }
    }
    // Material boundaries must not be exposed triangle edges when the
    // chassis bottoms out. Weld all strips into one physical surface.
    let mut ground = Strip::default();
    let mut draw = |commands: &mut Commands, strip: Strip, color: Color| {
        let mesh = Mesh::new(
            PrimitiveTopology::TriangleList,
            RenderAssetUsages::default(),
        )
        .with_inserted_attribute(Mesh::ATTRIBUTE_POSITION, strip.vertices)
        .with_inserted_indices(Indices::U32(strip.faces.into_flattened()))
        .with_computed_normals();
        commands.spawn((
            Mesh3d(meshes.add(mesh)),
            MeshMaterial3d(materials.add(color)),
        ));
    };
    draw(&mut commands, embankment, grass);
    for (strip, color) in [
        (pavement, asphalt),
        (paint, white),
        (turf, grass),
        (stripes, red),
    ] {
        let Strip {
            vertices: points,
            faces: triangles,
        } = strip;
        let base = ground.vertices.len() as u32;
        ground.vertices.extend_from_slice(&points);
        ground
            .faces
            .extend(triangles.iter().map(|face| face.map(|index| index + base)));

        // Keep material-specific geometry queryable by the suspension rays only.
        let mut collider = commands.spawn((
            RigidBody::Static,
            Collider::trimesh(points.clone(), triangles.clone()),
            CollisionLayers::ALL_MEMBERSHIPS,
        ));
        if color == grass {
            collider.insert(Grass);
        }
        draw(
            &mut commands,
            Strip {
                vertices: points,
                faces: triangles,
            },
            color,
        );
    }
    commands.spawn((
        RigidBody::Static,
        CollisionLayers::new(0b10, LayerMask::ALL),
        Collider::trimesh_with_config(
            ground.vertices,
            ground.faces,
            TrimeshFlags::FIX_INTERNAL_EDGES,
        ),
    ));
    let size = 2. * half / 12.;
    let tile = meshes.add(Cuboid::new(size, 0.003, size));
    let paint = materials.add(white);
    for i in 0..12 {
        commands.spawn((
            Mesh3d(tile.clone()),
            MeshMaterial3d(paint.clone()),
            Transform::from_xyz((i as f32 - 5.5) * size, 0., -size * (i % 2) as f32),
        ));
    }
}

/// Follow the outside of the curb, including the closing segment.
fn borders(road: &[Section]) -> Strip {
    let mut walls = Strip::default();
    for (&a, &b) in road.iter().zip(road.iter().cycle().skip(1)) {
        for offset in [-1., 1.] {
            let [p, q] = [a, b].map(|s| s.point(offset * (HALF_WIDTH + 0.2)));
            let up = Vec3::Y * 0.45;
            walls.quad([p, p + up, q, q + up]);
        }
    }
    walls
}

/// Start at the previous station so adjacent hairpin legs cannot steal a match.
pub(crate) fn nearest_station(road: &[Section], p: Vec3, mut i: usize) -> usize {
    let n = road.len();
    let distance = |i: usize| (road[i].center - p).xz().length_squared();
    loop {
        let prev = (i + n - 1) % n;
        let next = (i + 1) % n;
        if distance(prev) < distance(i) {
            i = prev;
        } else if distance(next) < distance(i) {
            i = next;
        } else {
            return i;
        }
    }
}
#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn rumble_strips_follow_apexes_and_exits() {
        let road = circuit();
        for side in [-1., 1.] {
            assert!(!curb(&road, 100, side));
        }
        for (i, side) in [
            (250, -1.),
            (310, 1.),
            (560, 1.),
            (660, -1.),
            (1200, 1.),
            (20, -1.),
        ] {
            assert!(curb(&road, i, side), "section {i}");
            assert!(!curb(&road, i, -side));
            assert!(edge_height(&road, i, side) > edge_height(&road, i + 1, side));
        }
    }
}
