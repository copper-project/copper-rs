//! Household obstacles on an open garage floor for the 1:10 truck.
use crate::track::{Course, Section, Strip};
use avian3d::prelude::*;
use bevy::{mesh::Indices, prelude::*, render::render_resource::PrimitiveTopology};

pub const ORIGIN: Vec3 = Vec3::new(-16., 0., 8.);
const TURN_X: f32 = 1.27;
const TURN_Z: f32 = -21.;
const TURN_HANDLE: f32 = 0.7014;
pub const CAN: Vec3 = Vec3::new(TURN_X, 0., TURN_Z);

const RAMP_X: f32 = 5.8;
const RAMP_HALF: f32 = 0.58;
const RAMP_SHOULDER: f32 = 0.62;
const RAMP_START: f32 = -10.55;
const RAMP_LIP: f32 = -9.0;
const RAMP_END: f32 = -7.4;
const RAMP_RISE: f32 = 0.15;
const RIGHT_TURN_Z: f32 = 4.28;
const RIGHT_TURN_RADIUS: f32 = 1.45;
const RIGHT_TURN_HANDLE: f32 = RIGHT_TURN_RADIUS * 0.5523;
pub const CARTON_EXIT: Vec2 = Vec2::new(RAMP_X, 3.62);
const CARTON_DEPTH: f32 = 0.96;

// Gate center and clear distance to each box bank, from west to east.
const GATES: [(Vec2, [f32; 2]); 4] = [
    (Vec2::new(-1.12, -4.3), [0.675, 0.675]),
    (Vec2::new(1.12, -8.7), [1.07, 0.69]),
    (Vec2::new(-1.12, -13.1), [0.675, 1.07]),
    (Vec2::new(RAMP_X, -13.2), [0.62, 0.62]),
];

// Nominal route and tangents for recovery, with the return leg on the right.
const KNOTS: [(Vec2, Vec2); 15] = [
    (Vec2::new(0., 0.), Vec2::new(0., -1.6)),
    (GATES[0].0, Vec2::new(0., -1.56)),
    (GATES[1].0, Vec2::new(0., -1.56)),
    (GATES[2].0, Vec2::new(0., -1.56)),
    (Vec2::new(0., -16.95), Vec2::new(0., -1.4)),
    (Vec2::new(0., TURN_Z), Vec2::new(0., -TURN_HANDLE)),
    (
        Vec2::new(TURN_X, TURN_Z - TURN_X),
        Vec2::new(TURN_HANDLE, 0.),
    ),
    (Vec2::new(2. * TURN_X, TURN_Z), Vec2::new(0., TURN_HANDLE)),
    (Vec2::new(2. * TURN_X, -19.), Vec2::new(0., 1.82)),
    (Vec2::new(RAMP_X, -14.4), Vec2::new(0., 1.82)),
    (Vec2::new(5.8, -5.5), Vec2::new(0., 1.8)),
    (
        Vec2::new(RAMP_X, RIGHT_TURN_Z),
        Vec2::new(0., RIGHT_TURN_HANDLE),
    ),
    (
        Vec2::new(RAMP_X - RIGHT_TURN_RADIUS, RIGHT_TURN_Z + RIGHT_TURN_RADIUS),
        Vec2::new(-RIGHT_TURN_HANDLE, 0.),
    ),
    (
        Vec2::new(1.55, RIGHT_TURN_Z + RIGHT_TURN_RADIUS),
        Vec2::new(-0.856, 0.),
    ),
    (Vec2::new(0., RIGHT_TURN_Z - 0.10), Vec2::new(0., -0.856)),
];

fn rail(section: Section, side: f32) -> Vec3 {
    let p = section.center - ORIGIN;
    // The inner faces meet around the rounded nose of the same divider.
    let apron = 0.25 * ((-p.z - 18.5) / 2.5).clamp(0., 1.) * (-side).max(0.);
    let width = GATES
        .into_iter()
        .fold(1.2 + apron, |width, (center, [west, east])| {
            let near = ((1.8 - (p.z - center.y).abs()) / 1.62).clamp(0., 1.);
            if near > 0. && (p.x - center.x).abs() < 1.4 {
                let gap = if section.right.x * side < 0. {
                    west
                } else {
                    east
                };
                width.min(1.2_f32.lerp(gap, near))
            } else {
                width
            }
        });
    section.point(side * width).with_y(0.)
}

pub fn border(section: Section, side: f32) -> Option<Vec3> {
    let p = section.center - ORIGIN;
    let boxes = GATES
        .into_iter()
        .any(|(center, _)| (p.x - center.x).abs() < 1.4 && (p.z - center.y).abs() < 0.20);
    let carton = (p.x - CARTON_EXIT.x).abs() < 1.4
        && (CARTON_EXIT.y - CARTON_DEPTH..=CARTON_EXIT.y).contains(&p.z);
    (!boxes && !carton).then(|| rail(section, side))
}

fn height(p: Vec2) -> f32 {
    if !(RAMP_START..=RAMP_END).contains(&p.y) {
        return 0.;
    }
    let t = if p.y <= RAMP_LIP {
        (p.y - RAMP_START) / (RAMP_LIP - RAMP_START)
    } else {
        (RAMP_END - p.y) / (RAMP_END - RAMP_LIP)
    };
    let shoulder = 1. - ((p.x - RAMP_X).abs() - RAMP_HALF).max(0.) / RAMP_SHOULDER;
    RAMP_RISE * (1. - (std::f32::consts::PI * t).cos()) * 0.5 * shoulder.max(0.)
}

pub fn course() -> Course {
    let mut points = Vec::new();
    let mut distance = vec![0.];
    for i in 0..KNOTS.len() {
        let (a, outgoing) = KNOTS[i];
        let (b, incoming) = KNOTS[(i + 1) % KNOTS.len()];
        for j in 0..=128 {
            if j == 0 && i != 0 {
                continue;
            }
            let t = j as f32 / 128.;
            let u = 1. - t;
            let p = u.powi(3) * a
                + 3. * u * t * (u * (a + outgoing) + t * (b - incoming))
                + t.powi(3) * b;
            let point = ORIGIN + Vec3::new(p.x, height(p), p.y);
            if let Some(&previous) = points.last() {
                distance.push(distance.last().unwrap() + point.distance(previous));
            }
            points.push(point);
        }
    }
    let lap = *distance.last().unwrap();
    let count = (lap / 0.1).round() as usize;
    let centers: Vec<_> = (0..count)
        .map(|i| {
            let s = lap * i as f32 / count as f32;
            let j = distance.partition_point(|&d| d <= s) - 1;
            points[j].lerp(
                points[j + 1],
                (s - distance[j]) / (distance[j + 1] - distance[j]),
            )
        })
        .collect();
    let road = centers
        .iter()
        .enumerate()
        .map(|(i, &center)| {
            let along = centers[(i + 1) % count] - centers[(i + count - 1) % count];
            Section::new(center, along.cross(Vec3::Y).normalize())
        })
        .collect();
    let turns = [1, 2, 3, 6, 12, 13]
        .map(|knot| (distance[knot * 128] / lap * count as f32).round() as usize)
        .to_vec();
    Course { road, turns }
}

fn mesh(strip: &Strip) -> Mesh {
    Mesh::new(PrimitiveTopology::TriangleList, default())
        .with_inserted_attribute(Mesh::ATTRIBUTE_POSITION, strip.vertices.clone())
        .with_inserted_indices(Indices::U32(strip.faces.clone().into_flattened()))
        .with_computed_normals()
}

fn floor(
    commands: &mut Commands,
    meshes: &mut Assets<Mesh>,
    materials: &mut Assets<StandardMaterial>,
) {
    let [
        mut concrete,
        mut binder,
        mut spines,
        mut shoulders,
        mut ground,
    ] = std::array::from_fn(|_| Strip::default());
    let left = RAMP_X - RAMP_HALF;
    let right = RAMP_X + RAMP_HALF;
    let xs = [
        -5.,
        left - RAMP_SHOULDER,
        left,
        RAMP_X - 0.025,
        RAMP_X + 0.025,
        right,
        right + RAMP_SHOULDER,
        11.,
    ];
    let mut rows = vec![-26., RAMP_START];
    for (start, end) in [(RAMP_START, RAMP_LIP), (RAMP_LIP, RAMP_END)] {
        rows.extend((1..24).map(|i| start.lerp(end, i as f32 / 24.)));
        rows.push(end);
    }
    rows.push(8.);
    for zs in rows.windows(2) {
        for (i, edge) in xs.windows(2).enumerate() {
            let raised = (1..=5).contains(&i) && zs[0] >= RAMP_START && zs[1] <= RAMP_END;
            let point = |x, z| {
                let y = if raised { height(Vec2::new(x, z)) } else { 0. };
                ORIGIN + Vec3::new(x, y, z)
            };
            let quad = [
                point(edge[0], zs[1]),
                point(edge[1], zs[1]),
                point(edge[0], zs[0]),
                point(edge[1], zs[0]),
            ];
            ground.quad(quad);
            if raised {
                if i == 3 {
                    spines.quad(quad);
                } else if i == 1 || i == 5 {
                    shoulders.quad(quad);
                } else {
                    binder.quad(quad);
                }
            } else {
                concrete.quad(quad);
            }
        }
    }
    for (strip, color) in [
        (concrete, 0x77767a),
        (binder, 0x7e2940),
        (spines, 0x38212d),
        (shoulders, 0x95724d),
    ] {
        commands.spawn((
            Mesh3d(meshes.add(mesh(&strip))),
            MeshMaterial3d(materials.add(Color::srgb_u8(
                (color >> 16) as u8,
                (color >> 8) as u8,
                color as u8,
            ))),
        ));
    }
    commands.spawn((
        RigidBody::Static,
        CollisionLayers::ALL_MEMBERSHIPS,
        Collider::trimesh(ground.vertices.clone(), ground.faces.clone()),
        crate::grip::Patches::default(),
    ));
    commands.spawn((
        RigidBody::Static,
        CollisionLayers::new(0b10, LayerMask::ALL),
        Collider::trimesh_with_config(
            ground.vertices,
            ground.faces,
            TrimeshFlags::FIX_INTERNAL_EDGES,
        ),
    ));
}

struct Props<'a, 'w, 's> {
    commands: &'a mut Commands<'w, 's>,
    cube: Handle<Mesh>,
}

impl Props<'_, '_, '_> {
    fn block(&mut self, center: Vec3, size: Vec3, material: &Handle<StandardMaterial>) -> Entity {
        self.commands
            .spawn((
                Mesh3d(self.cube.clone()),
                MeshMaterial3d(material.clone()),
                Transform::from_translation(ORIGIN + center).with_scale(size),
            ))
            .id()
    }

    fn solid(&mut self, center: Vec3, size: Vec3, material: &Handle<StandardMaterial>) {
        let id = self.block(center, size, material);
        self.commands.entity(id).insert((
            RigidBody::Static,
            CollisionLayers::new(0b10, LayerMask::ALL),
            Collider::cuboid(1., 1., 1.),
        ));
    }

    fn tape(&mut self, a: Vec2, b: Vec2, width: f32, material: &Handle<StandardMaterial>) {
        let direction = b - a;
        let center = (a + b) * 0.5;
        self.commands.spawn((
            Mesh3d(self.cube.clone()),
            MeshMaterial3d(material.clone()),
            Transform::from_xyz(ORIGIN.x + center.x, 0.001, ORIGIN.z + center.y)
                .with_rotation(Quat::from_rotation_y(direction.x.atan2(direction.y)))
                .with_scale(Vec3::new(width, 0.001, direction.length())),
        ));
    }
}

fn carton(
    props: &mut Props,
    cardboard: &Handle<StandardMaterial>,
    kraft: &Handle<StandardMaterial>,
    paper: &Handle<StandardMaterial>,
) {
    const WIDTH: f32 = 1.28;
    const JAMB_DEPTH: f32 = 0.70;
    const HEIGHT: f32 = 0.95;
    const THICKNESS: f32 = 0.018;
    const EXIT_WIDTH: f32 = 0.74;
    const EXIT_HEIGHT: f32 = 0.37;

    let (x, z) = (CARTON_EXIT.x, CARTON_EXIT.y);
    let jamb = (WIDTH - EXIT_WIDTH) * 0.5;
    for side in [-1., 1.] {
        props.solid(
            Vec3::new(
                x + side * (WIDTH - THICKNESS) * 0.5,
                HEIGHT * 0.5,
                z - CARTON_DEPTH * 0.5,
            ),
            Vec3::new(THICKNESS, HEIGHT, CARTON_DEPTH),
            cardboard,
        );
        props.solid(
            Vec3::new(x + side * (EXIT_WIDTH + jamb) * 0.5, HEIGHT * 0.5, z),
            Vec3::new(jamb, HEIGHT, THICKNESS),
            cardboard,
        );
        // Fold the cardboard inward to guide the truck to the cutout.
        let entry = Vec2::new(x + side * (WIDTH * 0.5 - 0.03), z - JAMB_DEPTH);
        let exit = Vec2::new(x + side * (EXIT_WIDTH + THICKNESS) * 0.5, z);
        let span = exit - entry;
        let center = (entry + exit) * 0.5;
        props.commands.spawn((
            Mesh3d(props.cube.clone()),
            MeshMaterial3d(cardboard.clone()),
            Transform::from_translation(ORIGIN + Vec3::new(center.x, HEIGHT * 0.5, center.y))
                .with_rotation(Quat::from_rotation_y(span.x.atan2(span.y)))
                .with_scale(Vec3::new(THICKNESS, HEIGHT, span.length())),
            RigidBody::Static,
            CollisionLayers::new(0b10, LayerMask::ALL),
            Collider::cuboid(1., 1., 1.),
        ));
        props.block(
            Vec3::new(
                x + side * (EXIT_WIDTH + 0.012) * 0.5,
                EXIT_HEIGHT * 0.5,
                z + 0.01,
            ),
            Vec3::new(0.012, EXIT_HEIGHT, 0.003),
            kraft,
        );
    }
    props.solid(
        Vec3::new(x, (HEIGHT + EXIT_HEIGHT) * 0.5, z),
        Vec3::new(EXIT_WIDTH, HEIGHT - EXIT_HEIGHT, THICKNESS),
        cardboard,
    );
    props.solid(
        Vec3::new(x, HEIGHT - THICKNESS * 0.5, z - CARTON_DEPTH * 0.5),
        Vec3::new(WIDTH, THICKNESS, CARTON_DEPTH),
        cardboard,
    );
    props.block(
        Vec3::new(x, HEIGHT + 0.001, z - CARTON_DEPTH * 0.5),
        Vec3::new(0.07, 0.002, CARTON_DEPTH),
        kraft,
    );
    props.block(
        Vec3::new(x + 0.12, 0.69, z + 0.0105),
        Vec3::new(0.23, 0.14, 0.002),
        paper,
    );
}

pub fn spawn(
    commands: &mut Commands,
    meshes: &mut Assets<Mesh>,
    materials: &mut Assets<StandardMaterial>,
) {
    floor(commands, meshes, materials);
    let mut color = |r, g, b| materials.add(Color::srgb_u8(r, g, b));
    let paper = color(240, 225, 192);
    let violet = color(162, 117, 207);
    let orange = color(241, 98, 48);
    let dark = color(53, 48, 56);
    let kraft = color(147, 104, 65);
    let boxes = [color(185, 130, 78), color(126, 60, 113), color(81, 102, 83)];
    let red = color(207, 32, 49);
    let foil = color(205, 211, 218);

    let mut props = Props {
        commands,
        cube: meshes.add(Cuboid::default()),
    };

    // Real shoeboxes give each gate its own clear width.
    for (i, (center, [west, east])) in GATES.into_iter().enumerate() {
        let (x, z) = (center.x, center.y);
        for (side, half) in [(-1., west), (1., east)] {
            for (layer, delta) in [0., 0.22, 0.44].into_iter().enumerate() {
                let x = x + side * (half + 0.1075 + delta);
                let material = &boxes[(i + layer) % boxes.len()];
                for y in [0., 0.138] {
                    props.solid(
                        Vec3::new(x, y + 0.064, z),
                        Vec3::new(0.21, 0.128, 0.35),
                        material,
                    );
                    props.block(
                        Vec3::new(x, y + 0.126, z),
                        Vec3::new(0.215, 0.022, 0.36),
                        material,
                    );
                    props.block(
                        Vec3::new(x, y + 0.09, z + 0.176),
                        Vec3::new(0.055, 0.012, 0.002),
                        &dark,
                    );
                }
                props.block(
                    Vec3::new(x, 0.277, z),
                    Vec3::new(0.092, 0.002, 0.125),
                    &paper,
                );
            }
        }
        props.tape(
            Vec2::new(x - west, z),
            Vec2::new(x + east, z),
            0.045,
            &violet,
        );
    }

    carton(&mut props, &boxes[0], &kraft, &paper);

    // Masking-tape starting box and a crosswalk on the return apron.
    for x in [-0.46, 0.46] {
        props.tape(Vec2::new(x, 0.45), Vec2::new(x, -0.22), 0.035, &paper);
    }
    props.tape(
        Vec2::new(-0.46, -0.22),
        Vec2::new(0.46, -0.22),
        0.035,
        &paper,
    );
    for i in -4..=4 {
        let x = RAMP_X + i as f32 * 0.30;
        props.tape(Vec2::new(x, -4.1), Vec2::new(x, -3.55), 0.15, &paper);
    }
    // A corner arrow just beyond the cutout shows which way the exit goes.
    let tip = Vec2::new(RAMP_X - 0.76, RIGHT_TURN_Z + 0.74);
    let bend = Vec2::new(RAMP_X, tip.y);
    props.tape(bend - Vec2::Y * 0.49, bend, 0.045, &orange);
    props.tape(bend, tip, 0.045, &orange);
    for side in [-1., 1.] {
        props.tape(tip, tip + Vec2::new(0.23, side * 0.18), 0.045, &orange);
    }
    for x in [-2.9, 9.5] {
        props.tape(Vec2::new(x, -23.9), Vec2::new(x, 5.7), 0.021, &dark);
    }
    for z in [-21.5, -15., -6.1, 4.5] {
        props.tape(Vec2::new(-4.9, z), Vec2::new(10.95, z), 0.021, &dark);
    }

    // Paired hardback stacks hold the spread binder covers at the lip.
    for side in [-1., 1.] {
        let x = RAMP_X + side * 0.41;
        for (i, color) in boxes.iter().enumerate() {
            let y = 0.022 + i as f32 * 0.043;
            props.block(
                Vec3::new(x, y, RAMP_LIP),
                Vec3::new(0.29, 0.04, 0.22),
                color,
            );
            props.block(
                Vec3::new(x, y, RAMP_LIP + 0.111),
                Vec3::new(0.27, 0.026, 0.003),
                &paper,
            );
        }
    }
    for i in 0..8 {
        props.block(
            Vec3::new(
                RAMP_X + (i as f32 - 3.5) * 0.138,
                RAMP_RISE + 0.002,
                RAMP_LIP,
            ),
            Vec3::new(0.138, 0.003, 0.041),
            if i % 2 == 0 { &orange } else { &dark },
        );
    }

    // Raise the can to the scanner's sweep using three rolls of packing tape.
    props.tape(CAN.xz(), CAN.xz() + Vec2::Y * 2., 0.14, &violet);
    let raise = 0.096;
    for (radius, depth, y) in [(0.055, 0.144, 0.072), (0.033, 0.118, 0.107 + raise)] {
        props.commands.spawn((
            RigidBody::Static,
            CollisionLayers::new(0b10, LayerMask::ALL),
            Collider::cylinder(radius, depth),
            Transform::from_translation(ORIGIN + CAN + Vec3::Y * y),
        ));
    }
    for (radius, depth, y, material) in [
        (0.055, 0.048, 0.024, &paper),
        (0.055, 0.048, 0.072, &kraft),
        (0.055, 0.048, 0.120, &paper),
        (0.033, 0.115, 0.1055 + raise, &red),
        (0.0332, 0.009, 0.098 + raise, &paper),
        (0.030, 0.004, 0.164 + raise, &foil),
    ] {
        props.commands.spawn((
            Mesh3d(meshes.add(Cylinder::new(radius, depth))),
            MeshMaterial3d(material.clone()),
            Transform::from_translation(ORIGIN + CAN + Vec3::Y * y),
        ));
    }
    props.block(
        CAN + Vec3::new(0.003, 0.167 + raise, 0.004),
        Vec3::new(0.011, 0.002, 0.017),
        &dark,
    );
    for i in 0..6 {
        let angle = i as f32 * std::f32::consts::PI / 3.;
        let from = CAN.xz() + Vec2::from_angle(angle) * 0.15;
        let to = CAN.xz() + Vec2::from_angle(angle) * 0.23;
        props.tape(from, to, 0.018, &orange);
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn gymkhana_grid_route_and_binder_lip_align() {
        let Course { road, turns } = course();
        assert_eq!(road[0].center, ORIGIN);
        assert!(road[0].right.dot(Vec3::X) > 0.999);
        assert!(road.len() > 400);
        assert!(road.iter().any(|section| section.center.y > 0.13));
        let (east, [west_clearance, _]) = GATES[1];
        for i in [0, 2] {
            let (west, [_, east_clearance]) = GATES[i];
            assert!(west.x + east_clearance < east.x - west_clearance);
        }
        let apex = road[turns[3]];
        assert!((apex.center.distance(ORIGIN + CAN) - TURN_X).abs() < 0.04);
        let at_entry = Section::new(ORIGIN + Vec3::new(0., 0., TURN_Z), Vec3::X);
        let at_exit = Section::new(ORIGIN + Vec3::new(2. * TURN_X, 0., TURN_Z), Vec3::NEG_X);
        assert!((rail(at_entry, 1.).distance(rail(at_exit, 1.)) - 0.14).abs() < 0.001);
        for (a, b) in road.iter().zip(road.iter().cycle().skip(1)) {
            assert!((a.center.distance(b.center) - 0.1).abs() < 0.008);
            for side in [-1., 1.] {
                assert!(
                    (rail(*b, side) - rail(*a, side)).dot(b.center - a.center) > 0.,
                    "fold at {:?}",
                    a.center - ORIGIN
                );
            }
        }
    }
}
