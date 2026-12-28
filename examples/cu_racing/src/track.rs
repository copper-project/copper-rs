//! Circuit geometry shared by the rendered road, tire surfaces and LiDAR borders.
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
pub(crate) const NOMINAL_LIMIT: f32 = HALF_WIDTH + 0.2;

#[derive(Clone, Copy, Default, PartialEq, Eq, Resource, clap::ValueEnum)]
pub enum Track {
    #[default]
    Laguna,
    Gymkhana,
}

impl Track {
    pub fn start(self) -> Vec3 {
        let origin = match self {
            Self::Laguna => Vec3::ZERO,
            Self::Gymkhana => crate::gymkhana::ORIGIN,
        };
        origin + crate::car::START
    }
}

#[derive(Resource)]
pub struct Course {
    pub road: Vec<Section>,
    pub turns: Vec<usize>,
}

impl Course {
    pub fn recovery(&self, pos: Vec3) -> Transform {
        // Ignore height so a fall off a crest still returns to the road.
        let distance = |s: &Section| s.center.xz().distance_squared(pos.xz());
        let (i, section) = self
            .road
            .iter()
            .enumerate()
            .min_by(|(_, a), (_, b)| distance(a).total_cmp(&distance(b)))
            .unwrap();
        let n = self.road.len();
        let along = self.road[(i + 1) % n].center - self.road[(i + n - 1) % n].center;
        let normal = section.right.cross(along).normalize();
        Transform::from_translation(section.center + normal * crate::car::START.y)
            .looking_to(along, normal)
    }
}

#[derive(Debug, Clone, Copy, serde::Serialize, serde::Deserialize)]
pub struct Section {
    pub center: Vec3,
    pub(crate) right: Vec3,
    /// Measured distances from the reference center to the left and right limits.
    pub(crate) limits: [f32; 2],
}

impl Section {
    pub(crate) const fn new(center: Vec3, right: Vec3) -> Self {
        Self {
            center,
            right,
            limits: [NOMINAL_LIMIT; 2],
        }
    }

    pub(crate) fn point(self, offset: f32) -> Vec3 {
        self.center + self.right * offset
    }

    pub(crate) fn wall(self, side: usize) -> Vec3 {
        self.point(if side == 0 {
            -self.limits[0]
        } else {
            self.limits[1]
        })
    }
}

#[cfg(test)]
pub fn circuit() -> Vec<Section> {
    let mut road = Vec::new();
    // Begin 6 m behind the grid. The first 24 m are flat.
    for i in 0..240 {
        road.push(Section::new(
            Vec3::new(0., 0., 6. - i as f32 * 0.1),
            Vec3::X,
        ));
    }
    // Integrate a symmetric left-right at constant 3D arc step. Zero grade
    // at both joins. Only the length and drop come from the design brief.
    let mut center = Vec3::new(0., 0., -18.);
    for i in 0..140 {
        let t = i as f32 / 140.;
        let yaw = |t: f32| Quat::from_rotation_y(0.53 * (TAU * t).sin());
        road.push(Section::new(center, yaw(t) * Vec3::X));
        let y = 0.9 * ((PI * (t + 1. / 140.)).cos() - 1.);
        let ds: f32 = 13.72 / 140.;
        center += yaw(t + 0.5 / 140.) * Vec3::NEG_Z * (ds * ds - (y - center.y).powi(2)).sqrt();
        center.y = y;
    }
    for i in 0..100 {
        road.push(Section::new(center - Vec3::Z * i as f32 * 0.1, Vec3::X));
    }
    let end = center.z - 10.;
    let hairpin = |z, y, angle: f32| {
        let right = Quat::from_rotation_y(-angle) * Vec3::X;
        Section::new(Vec3::new(5., y, z) - 5. * right, right)
    };
    for i in 0..160 {
        road.push(hairpin(end, -1.8, PI * i as f32 / 160.));
    }
    for i in 0..480 {
        let t = i as f32 / 480.;
        road.push(Section::new(
            Vec3::new(10., -0.9 * (1. + (PI * t).cos()), end + (6. - end) * t),
            Vec3::NEG_X,
        ));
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
pub(crate) struct Strip {
    pub(crate) vertices: Vec<Vec3>,
    pub(crate) faces: Vec<[u32; 3]>,
}

impl Strip {
    pub(crate) fn quad(&mut self, points: [Vec3; 4]) {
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
    track: Option<Res<Track>>,
) {
    let track = track.as_deref().copied().unwrap_or_default();
    if track == Track::Gymkhana {
        let course = crate::gymkhana::course();
        crate::gymkhana::spawn(&mut commands, &mut meshes, &mut materials);
        spawn_borders(
            &mut commands,
            &mut meshes,
            &mut materials,
            borders(&course.road, crate::gymkhana::border),
            Color::srgba(0.67, 0.62, 0.95, 0.24),
        );
        skidpad(
            &mut commands,
            &mut meshes,
            &mut materials,
            Color::srgb_u8(62, 68, 77),
            Color::srgb_u8(244, 240, 219),
        );
        commands.insert_resource(course);
        return;
    }
    let course = crate::laguna::course();
    crate::neighborhood::spawn(&mut commands, &mut meshes, &mut materials, &course);
    surface(
        commands.reborrow(),
        &mut meshes,
        &mut materials,
        &course.road,
        HALF_WIDTH,
        HALF_WIDTH + 1.,
        track.start().with_y(0.),
    );
    spawn_borders(
        &mut commands,
        &mut meshes,
        &mut materials,
        borders(&course.road, |section, side| {
            Some(section.wall(usize::from(side > 0.)))
        }),
        Color::srgba(0.35, 0.8, 1., 0.26),
    );
    commands.insert_resource(course);
}

fn spawn_borders(
    commands: &mut Commands,
    meshes: &mut Assets<Mesh>,
    materials: &mut Assets<StandardMaterial>,
    walls: Strip,
    color: Color,
) {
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
            base_color: color,
            alpha_mode: AlphaMode::Blend,
            double_sided: true,
            cull_mode: None,
            ..default()
        })),
        bevy::light::NotShadowCaster,
    ));
}

#[cfg(test)]
pub fn spawn_fixture(
    commands: Commands,
    mut meshes: ResMut<Assets<Mesh>>,
    mut materials: ResMut<Assets<StandardMaterial>>,
) {
    surface(
        commands,
        &mut meshes,
        &mut materials,
        &circuit(),
        1.2,
        4.,
        Vec3::ZERO,
    );
}

fn pavement_lanes(half: f32) -> [f32; 9] {
    std::array::from_fn(|k| half * (k as f32 - 4.) / 4.)
}

fn surface(
    mut commands: Commands,
    meshes: &mut Assets<Mesh>,
    materials: &mut Assets<StandardMaterial>,
    road: &[Section],
    half: f32,
    runoff: f32,
    grid: Vec3,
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
        let lanes = pavement_lanes(half);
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
        } else if color == asphalt {
            collider.insert(crate::grip::Patches::default());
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
            Transform::from_translation(
                grid + Vec3::new((i as f32 - 5.5) * size, 0., -size * (i % 2) as f32),
            ),
        ));
    }
}

fn layout(course: &Course, seed: u32) -> crate::grip::Patches {
    use crate::grip::{Patch, Patches};
    let mut state = u64::from(seed);
    let mut unit = || {
        // SplitMix64, independent of frame timing and the car's path.
        state = state.wrapping_add(0x9e3779b97f4a7c15);
        let mut h = state;
        h = (h ^ (h >> 30)).wrapping_mul(0xbf58476d1ce4e5b9);
        h = (h ^ (h >> 27)).wrapping_mul(0x94d049bb133111eb);
        ((h ^ (h >> 31)) >> 40) as f32 / 16777216.
    };
    let road = &course.road;
    let mut spots = Vec::new();
    // A broad slick near each apex, with smaller spots on entry and exit.
    // Mix the same three size ranges around the rest of the lap.
    let corners = course
        .turns
        .iter()
        .copied()
        .flat_map(|a| [(Some((a, 0)), 2), (Some((a, -1)), 0), (Some((a, 1)), 1)]);
    let scattered = (0..24).map(|i| (None, i % 3));
    for (corner, size) in corners.chain(scattered) {
        let (min, max) = [(0.12_f32, 0.30), (0.32, 0.60), (0.65, 0.94)][size];
        let radii = Vec2::new(min.lerp(max, unit()), (0.65 * min).lerp(max, unit()));
        let radius = radii.max_element();
        for _ in 0..12 {
            let (i, lateral) = if let Some((a, direction)) = corner {
                let n = road.len();
                let side = road[(a + 15) % n]
                    .right
                    .cross(road[(a + n - 15) % n].right)
                    .y
                    .signum();
                let offset = if direction == 0 {
                    (unit() * 5.) as isize - 2
                } else {
                    direction * (11 + (unit() * 7.) as isize)
                };
                (
                    (a + n).wrapping_add_signed(offset) % n,
                    side * (0.45 + 0.5 * unit()),
                )
            } else {
                ((unit() * road.len() as f32) as usize, 2. * unit() - 1.)
            };
            let center = road[i].point(lateral * (HALF_WIDTH - radius)).xz();
            if spots
                .iter()
                .all(|p: &Patch| p.center.distance(center) > radius + p.bound)
            {
                spots.push(Patch::new(center, radii, PI * unit(), 0.05 + 0.10 * unit()));
                break;
            }
        }
    }
    Patches { spots }
}

pub fn update_patches(
    grip: Res<crate::grip::Grip>,
    course: Res<Course>,
    mut patches: Single<&mut crate::grip::Patches>,
) {
    if grip.is_changed() {
        **patches = grip.0.map_or_else(default, |seed| layout(&course, seed));
    }
}

#[derive(Component)]
pub(crate) struct WetAsphalt;

pub fn draw_patches(
    mut commands: Commands,
    course: Res<Course>,
    patches: Single<Ref<crate::grip::Patches>>,
    previous: Query<Entity, With<WetAsphalt>>,
    mut meshes: ResMut<Assets<Mesh>>,
    mut materials: ResMut<Assets<StandardMaterial>>,
    mut images: ResMut<Assets<Image>>,
) {
    use bevy::render::render_resource::{Extent3d, TextureDimension, TextureFormat};
    if !patches.is_changed() {
        return;
    }
    for entity in &previous {
        commands.entity(entity).despawn();
    }
    if patches.spots.is_empty() {
        return;
    }
    // Reuse pavement triangles so the patches follow grades and the Corkscrew.
    let mut strip = Strip::default();
    let mut uv = Vec::new();
    for spot in &patches.spots {
        for (i, section) in course.road.iter().enumerate() {
            let next = course.road[(i + 1) % course.road.len()];
            if section.center.xz().distance_squared(spot.center) > 4. {
                continue;
            }
            for lane in pavement_lanes(HALF_WIDTH).windows(2) {
                let points = [
                    section.point(lane[0]),
                    section.point(lane[1]),
                    next.point(lane[0]),
                    next.point(lane[1]),
                ];
                uv.extend(points.map(|p| (spot.local(p.xz()) * 0.5 + Vec2::splat(0.5)).to_array()));
                strip.quad(points);
            }
        }
    }
    let mesh = Mesh::new(PrimitiveTopology::TriangleList, default())
        .with_inserted_attribute(Mesh::ATTRIBUTE_POSITION, strip.vertices)
        .with_inserted_attribute(Mesh::ATTRIBUTE_UV_0, uv)
        .with_inserted_indices(Indices::U32(strip.faces.into_flattened()))
        .with_computed_normals();
    let mut pixels = Vec::new();
    for y in 0..64 {
        for x in 0..64 {
            let d = (Vec2::new(x as f32, y as f32) - Vec2::splat(31.5)).length();
            pixels.extend([255, 255, 255, ((31.5 - d) * 55.) as u8]);
        }
    }
    let mask = Image::new(
        Extent3d {
            width: 64,
            height: 64,
            depth_or_array_layers: 1,
        },
        TextureDimension::D2,
        pixels,
        TextureFormat::Rgba8UnormSrgb,
        default(),
    );
    commands.spawn((
        WetAsphalt,
        Mesh3d(meshes.add(mesh)),
        MeshMaterial3d(materials.add(StandardMaterial {
            base_color: Color::srgb_u8(17, 27, 48),
            base_color_texture: Some(images.add(mask)),
            alpha_mode: AlphaMode::Blend,
            perceptual_roughness: 0.19,
            depth_bias: 2.,
            ..default()
        })),
        bevy::light::NotShadowCaster,
    ));
}

fn borders(road: &[Section], edge: impl Fn(Section, f32) -> Option<Vec3>) -> Strip {
    let mut walls = Strip::default();
    let up = Vec3::Y * 0.45;
    for (&a, &b) in road.iter().zip(road.iter().cycle().skip(1)) {
        for side in [-1., 1.] {
            if let [Some(p), Some(q)] = [a, b].map(|section| edge(section, side)) {
                walls.quad([p, p + up, q, q + up]);
            }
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
    fn seeded_patches_favor_inside_apexes() {
        let course = crate::laguna::course();
        let spots = layout(&course, 0);
        assert_eq!(spots.spots, layout(&course, 0).spots);
        assert_ne!(spots.spots, layout(&course, 1).spots);
        let mut inside = 0;
        let mut total = 0;
        for seed in 0..32 {
            let patches = layout(&course, seed);
            assert!(patches.spots.len() >= 48);
            assert!(patches.spots.iter().filter(|p| p.bound <= 0.3).count() >= 8);
            assert!(patches.spots.iter().filter(|p| p.bound >= 0.65).count() >= 12);
            for p in &patches.spots {
                assert_eq!(patches.loss(p.center), p.peak);
                assert_eq!(patches.loss(p.center + Vec2::X * (p.bound + 0.001)), 0.);
                total += 1;
                if course.turns.iter().any(|&a| {
                    let turn = course.road[a];
                    let delta = p.center - turn.center.xz();
                    if delta.length_squared() >= 4. {
                        return false;
                    }
                    let nearest = nearest_station(&course.road, p.center.extend(0.).xzy(), a);
                    let section = course.road[nearest];
                    (p.center - section.center.xz()).dot(section.right.xz()) * bend(&course.road, a)
                        > 0.
                }) {
                    inside += 1;
                }
            }
        }
        assert!(inside * 2 > total, "{inside} of {total}");
    }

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
