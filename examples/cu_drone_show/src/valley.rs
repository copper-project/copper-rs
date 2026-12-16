//! Static terrain surrounding the show, in metres relative to its centre.
use bevy::{
    asset::RenderAssetUsages, mesh::Indices, prelude::*, render::render_resource::PrimitiveTopology,
};

const FLOOR: f32 = crate::formation::PAD_Y - 0.12;
const STEPS: u32 = 400;
const SPACING: f32 = 2.;

fn hash(p: IVec2) -> f32 {
    let n = (p.x as u32).wrapping_mul(0x9e3779b9) ^ (p.y as u32).wrapping_mul(0x85ebca6b);
    let n = (n ^ (n >> 16)).wrapping_mul(0x7feb352d);
    (n ^ (n >> 15)) as f32 / u32::MAX as f32
}

fn noise(p: Vec2) -> f32 {
    let cell = p.floor().as_ivec2();
    let f = p - p.floor();
    let row = |c| hash(c).lerp(hash(c + IVec2::X), f.x);
    row(cell).lerp(row(cell + IVec2::Y), f.y)
}

fn elevation(p: Vec2) -> f32 {
    let r = p.length();
    let rough = noise(p / 23.) + 0.5 * noise(p / 10.) + 0.25 * noise(p / 4.);
    let ridge = |radius: f32, width: f32, height: f32| {
        let offset = r - radius + 40. * (noise(p / 66.) - 0.5);
        (1. - offset.abs() / width).max(0.) * height
    };
    let peaks = ridge(354., 78., 35.)
        .max(ridge(276., 62., 28.))
        .max(ridge(212., 45., 17.));
    let relief = 0.28 + noise(p / 51.) * 0.65 + rough * 0.34;
    FLOOR + peaks * relief + rough * 2. * ((r - 20.) / 30.).clamp(0., 1.)
}

pub fn spawn(
    commands: &mut Commands,
    meshes: &mut Assets<Mesh>,
    materials: &mut Assets<StandardMaterial>,
) {
    let mut positions = Vec::new();
    let mut colors = Vec::new();
    let mut indices = Vec::new();
    let stride = STEPS + 1;
    for z in 0..=STEPS {
        for x in 0..=STEPS {
            let p = (Vec2::new(x as f32, z as f32) - STEPS as f32 * 0.5) * SPACING;
            let h = elevation(p);
            // Moonlit slopes fade into blue haze on the distant ridges.
            let slope = (elevation(p - Vec2::X * SPACING) - h) / SPACING;
            let light = (0.6 + slope * 0.45).clamp(0., 1.);
            let haze = ((p.length() - 185.) / 180.).clamp(0., 1.);
            let tint = Vec3::new(0.001, 0.002, 0.004)
                * (0.55 + noise(p / 15.) + 0.4 * noise(p / 4.))
                + Vec3::new(0.009, 0.014, 0.033) * haze
                + Vec3::new(0.009, 0.013, 0.026) * light * (h - FLOOR) / 50.;
            positions.push([p.x, h, p.y]);
            colors.push(tint.extend(1.).to_array());
            if z < STEPS && x < STEPS {
                let a = z * stride + x;
                let b = a + stride;
                indices.extend([a, b, a + 1, a + 1, b, b + 1]);
            }
        }
    }
    let terrain = Mesh::new(
        PrimitiveTopology::TriangleList,
        RenderAssetUsages::RENDER_WORLD,
    )
    .with_inserted_attribute(Mesh::ATTRIBUTE_POSITION, positions)
    .with_inserted_attribute(Mesh::ATTRIBUTE_COLOR, colors)
    .with_inserted_indices(Indices::U32(indices));
    commands.spawn((
        Mesh3d(meshes.add(terrain)),
        MeshMaterial3d(materials.add(StandardMaterial {
            unlit: true,
            ..default()
        })),
    ));

    // Scattered windows follow the foothills, well below the lights of the show.
    let window = meshes.add(Sphere::new(0.21).mesh().ico(1).unwrap());
    let warm = materials.add(StandardMaterial {
        base_color: Color::srgb(0.93, 0.67, 0.38),
        unlit: true,
        ..default()
    });
    for i in 0..36 {
        let (s, c) = (i as f32 * 2.4).sin_cos();
        let center = Vec2::new(s, c) * (219. + 42. * hash(IVec2::new(i, 1)));
        for j in 0..9 {
            let p =
                center + Vec2::new(hash(IVec2::new(i, j + 2)), hash(IVec2::new(i, j + 12))) * 14.;
            commands.spawn((
                Mesh3d(window.clone()),
                MeshMaterial3d(warm.clone()),
                Transform::from_xyz(p.x, elevation(p) + 1.5, p.y),
            ));
        }
    }
}
