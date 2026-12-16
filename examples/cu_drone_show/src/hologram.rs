//! Camera-facing projections from the top of each nearby airframe.
use crate::{
    Drone, Fleet,
    formation::PAD_Y,
    scene::{Airframe, Falling},
    viewer::FOV,
};
use bevy::{
    asset::RenderAssetUsages, camera::visibility::NoFrustumCulling, light::NotShadowCaster,
    prelude::*, render::render_resource::PrimitiveTopology,
};

#[derive(Resource, Default, Clone, Copy, PartialEq, Eq, Debug)]
pub(super) enum Mode {
    #[default]
    Off,
    Id,
    Speed,
    Height,
}

impl Mode {
    pub(super) fn next(self) -> Self {
        match self {
            Self::Off => Self::Id,
            Self::Id => Self::Speed,
            Self::Speed => Self::Height,
            Self::Height => Self::Off,
        }
    }

    pub(super) fn label(self) -> &'static str {
        match self {
            Self::Off => "Off",
            Self::Id => "Drone ID",
            Self::Speed => "Speed (m/s)",
            Self::Height => "Height (m)",
        }
    }
}

#[derive(Component)]
pub(super) struct ProjectionMesh;

pub(super) fn setup(mut commands: Commands, mut materials: ResMut<Assets<StandardMaterial>>) {
    commands.spawn((
        ProjectionMesh,
        NoFrustumCulling,
        NotShadowCaster,
        Visibility::Hidden,
        Mesh3d::default(),
        MeshMaterial3d(materials.add(StandardMaterial {
            unlit: true,
            alpha_mode: AlphaMode::Add,
            cull_mode: None,
            ..default()
        })),
    ));
}

type Frames<'w, 's> = Query<'w, 's, (&'static ChildOf, &'static Visibility), With<Airframe>>;
type Screen = (With<ProjectionMesh>, Without<Airframe>);

pub(super) fn project(
    mode: Res<Mode>,
    fleet: NonSend<Fleet>,
    camera: Single<&Transform, With<Camera3d>>,
    frames: Frames,
    drones: Query<(&Drone, &Transform), Without<Falling>>,
    mut projection: Single<(&mut Mesh3d, &mut Visibility), Screen>,
    mut meshes: ResMut<Assets<Mesh>>,
) {
    let (mesh, visibility) = &mut *projection;
    if *mode == Mode::Off {
        visibility.set_if_neq(Visibility::Hidden);
        return;
    }
    let mut nearby = Vec::new();
    for (parent, visible) in &frames {
        if *visible == Visibility::Hidden {
            continue;
        }
        let Ok((drone, pose)) = drones.get(parent.parent()) else {
            continue;
        };
        let origin = pose.transform_point(Vec3::Y * 0.06);
        let view = camera.rotation.inverse() * (origin - camera.translation);
        if -view.z > 0.02 {
            nearby.push((-view.z, view.truncate() / -view.z, origin, drone.0));
        }
    }
    nearby.sort_unstable_by(|a, b| a.0.total_cmp(&b.0));
    let mut occupied = Vec::<Rect>::new();
    let mut batch = Batch::default();
    for (depth, center, origin, id) in nearby {
        // Bound the angular size at both ends of the zoom range.
        let size = (0.12 / depth).clamp(0.014, 0.047);
        let bounds = Rect::from_corners(
            center + Vec2::new(-1.25, 0.) * size,
            center + Vec2::new(1.25, 2.45) * size,
        );
        if bounds.min.y > (FOV * 0.5).tan()
            || occupied.iter().any(|r| !r.intersect(bounds).is_empty())
        {
            continue;
        }
        occupied.push(bounds);
        let body = &fleet.bodies[id];
        let (value, tint) = match *mode {
            Mode::Id => (id, Vec3::new(0.18, 1.5, 2.)),
            Mode::Speed => (tenths(body.velocity.length()), Vec3::new(0.3, 2., 1.)),
            Mode::Height => (tenths(body.position.y - PAD_Y), Vec3::new(1.45, 0.7, 2.)),
            Mode::Off => unreachable!(),
        };
        let pose = Transform::from_translation(origin)
            .with_rotation(camera.rotation)
            .with_scale(Vec3::splat(depth * size));
        batch.display(pose, tint, value, *mode != Mode::Id);
    }
    if batch.positions.is_empty() {
        visibility.set_if_neq(Visibility::Hidden);
        return;
    }
    let geometry = Mesh::new(
        PrimitiveTopology::TriangleList,
        RenderAssetUsages::default(),
    )
    .with_inserted_attribute(Mesh::ATTRIBUTE_POSITION, batch.positions)
    .with_inserted_attribute(Mesh::ATTRIBUTE_COLOR, batch.colors);
    if let Some(mut current) = meshes.get_mut(mesh.id()) {
        *current = geometry;
    } else {
        mesh.0 = meshes.add(geometry);
    }
    visibility.set_if_neq(Visibility::Inherited);
}

fn tenths(value: f32) -> usize {
    (value * 10.).round().clamp(0., 999.) as usize
}

// One transparent draw for the whole fleet. Coordinates are in digit heights.
#[derive(Default)]
struct Batch {
    positions: Vec<[f32; 3]>,
    colors: Vec<[f32; 4]>,
}

impl Batch {
    fn display(&mut self, pose: Transform, tint: Vec3, value: usize, decimal: bool) {
        let mut stroke = |a: Vec2, b: Vec2, width: f32, alpha: f32| {
            let n = (b - a).normalize().perp() * (width * 0.5);
            for p in [a - n, b - n, b + n, a - n, b + n, a + n] {
                self.positions
                    .push(pose.transform_point(p.extend(0.)).to_array());
                self.colors.push(tint.extend(alpha).to_array());
            }
        };
        // Bright emitter with a soft halo.
        for (radius, alpha) in [(0.14, 0.06), (0.085, 0.19), (0.045, 1.)] {
            stroke(Vec2::NEG_X * radius, Vec2::X * radius, radius * 2., alpha);
        }
        stroke(Vec2::new(-1.12, 1.12), Vec2::new(1.12, 1.12), 0.028, 0.45);

        // Seven split segments, clockwise from the top, then the middle bar.
        const MASKS: [u8; 10] = [0x3f, 0x06, 0x5b, 0x4f, 0x66, 0x6d, 0x7d, 0x07, 0x7f, 0x6f];
        const SEGMENTS: [[f32; 4]; 7] = [
            [-0.21, 1., 0.21, 1.],
            [0.25, 0.94, 0.25, 0.56],
            [0.25, 0.44, 0.25, 0.06],
            [-0.21, 0., 0.21, 0.],
            [-0.25, 0.06, -0.25, 0.44],
            [-0.25, 0.56, -0.25, 0.94],
            [-0.21, 0.5, 0.21, 0.5],
        ];
        for (x, digit) in [
            (-0.74, value / 100),
            (0., value / 10 % 10),
            (0.74, value % 10),
        ] {
            let point = |dx, dy| Vec2::new(x + dx + 0.075 * dy, 1.28 + dy);
            for (i, [ax, ay, bx, by]) in SEGMENTS.into_iter().enumerate() {
                if MASKS[digit] & (1 << i) != 0 {
                    stroke(point(ax, ay), point(bx, by), 0.105, 0.82);
                }
            }
            if digit == 0 {
                stroke(point(-0.16, 0.21), point(-0.03, 0.45), 0.075, 0.72);
                stroke(point(0.03, 0.55), point(0.16, 0.79), 0.075, 0.72);
            }
        }
        if decimal {
            stroke(Vec2::new(0.32, 1.28), Vec2::new(0.42, 1.28), 0.11, 1.);
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn test_projection_tracks_airframe_visibility() {
        let mut app = App::new();
        app.init_resource::<Assets<Mesh>>()
            .init_resource::<Assets<StandardMaterial>>()
            .insert_non_send(crate::tests::test_fleet())
            .insert_resource(Mode::Id)
            .add_systems(Startup, setup)
            .add_systems(Update, (crate::scene::detail, project).chain());
        let world = app.world_mut();
        world.spawn((Camera3d::default(), Transform::default()));
        let drone = world.spawn((Drone(4), Transform::default())).id();
        world.spawn((Airframe, ChildOf(drone), Visibility::Hidden));
        for (distance, expected) in [
            (18., Visibility::Hidden),
            (2., Visibility::Inherited),
            (18., Visibility::Hidden),
        ] {
            app.world_mut()
                .get_mut::<Transform>(drone)
                .unwrap()
                .translation
                .z = -distance;
            app.update();
            let world = app.world_mut();
            let visibility = world
                .query_filtered::<&Visibility, With<ProjectionMesh>>()
                .single(world)
                .unwrap();
            assert_eq!(*visibility, expected);
        }
    }

    #[test]
    fn test_cycle() {
        let mut mode = Mode::default();
        assert_eq!(mode, Mode::Off);
        for expected in [Mode::Id, Mode::Speed, Mode::Height, Mode::Off] {
            mode = mode.next();
            assert_eq!(mode, expected);
        }
    }
}
