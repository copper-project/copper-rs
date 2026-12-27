//! Short-course truck shell lofted between sections traced on the supplied
//! side view. Project the original side and front photographs onto the panels.
use crate::car::mount;
use bevy::asset::RenderAssetUsages;
use bevy::image::{CompressedImageFormats, ImageSampler, ImageType};
use bevy::mesh::Indices;
use bevy::prelude::*;
use bevy::render::render_resource::PrimitiveTopology;

// Side image column, wheel opening/sill, fender edge, cab edge (pixels),
// half width (mm), and corresponding front-view scan line. The shoulders
// step inward at the doors. Both axle centers anchor the longitudinal scale.
const SECTIONS: &[[f32; 6]] = &[
    [78., 310., 260., 260., 117., 532.],
    [96., 265., 238., 238., 125., 506.],
    [119., 222., 211., 211., 131., 484.],
    [144., 202., 185., 185., 138., 465.],
    [175., 187., 164., 164., 141., 443.],
    [213., 178., 149., 149., 144., 414.],
    [256., 174., 142., 142., 146., 389.],
    [300., 179., 141., 141., 146., 367.],
    [339., 194., 144., 144., 144., 346.],
    [373., 218., 148., 148., 140., 327.],
    [400., 251., 153., 153., 136., 310.],
    [419., 290., 157., 157., 130., 302.],
    [446., 391., 163., 159., 124., 292.],
    [475., 393., 165., 141., 118., 259.],
    [530., 393., 164., 99., 113., 194.],
    [584., 393., 162., 58., 111., 125.],
    [624., 393., 160., 33., 111., 86.],
    [662., 393., 159., 24., 112., 73.],
    [745., 393., 155., 21., 114., 56.],
    [834., 393., 151., 21., 119., 32.],
    [876., 392., 149., 22., 125., 24.],
    [885., 318., 149., 22., 128., 20.],
    [898., 273., 148., 24., 132., 16.],
    [918., 241., 147., 26., 136., 15.],
    [943., 221., 146., 33., 139., 14.],
    [970., 207., 145., 47., 141., 13.],
    [996., 201., 145., 99., 142., 12.],
    [1030., 198., 144., 112., 143., 11.],
    [1066., 197., 144., 122., 144., 10.],
    [1110., 202., 145., 135., 144., 9.],
    [1155., 218., 147., 147., 143., 8.],
    [1192., 248., 149., 149., 142., 7.],
    [1216., 279., 151., 151., 141., 6.],
    [1230., 314., 153., 153., 140., 5.],
    [1280., 303., 158., 158., 138., 4.],
    [1348., 280., 171., 171., 132., 3.],
];

#[derive(Default)]
struct Panel {
    points: Vec<Vec3>,
    uv: Vec<Vec2>,
    triangles: Vec<u32>,
}

impl Panel {
    fn quad(&mut self, points: [Vec3; 4], uv: [Vec2; 4], reverse: bool) {
        let a = self.points.len() as u32;
        self.points.extend(points);
        self.uv.extend(uv);
        for [i, j, k] in [[0, 1, 2], [2, 1, 3]] {
            let face = if reverse { [i, k, j] } else { [i, j, k] };
            self.triangles.extend(face.map(|n| a + n));
        }
    }
    fn mesh(self) -> Mesh {
        Mesh::new(
            PrimitiveTopology::TriangleList,
            RenderAssetUsages::default(),
        )
        .with_inserted_attribute(Mesh::ATTRIBUTE_POSITION, self.points)
        .with_inserted_attribute(Mesh::ATTRIBUTE_UV_0, self.uv)
        .with_inserted_indices(Indices::U32(self.triangles))
        .with_computed_normals()
    }
}

fn section(row: [f32; 6], sign: f32) -> [Vec3; 5] {
    let [u, lower, belt, roof, width, _] = row;
    let height = |y: f32| (370. - y) * 0.406 - 19.4;
    let z = mount(0).z + (u - 252.) * (mount(2).z - mount(0).z) / 813.
        - 0.018 * ((150. - u) / 72.).clamp(0., 1.);
    let p = |x: f32, y: f32| Vec3::new(sign * x * 0.001, y * 0.001, z);
    let cab = ((belt - roof) / 120.).clamp(0., 1.);
    let crown = height(roof) + 3.;
    let center = if u < 446. {
        height(belt) - 12. * ((u - 78.) / 100.).clamp(0., 1.)
    } else if u >= 996. {
        height(belt) - 11.
    } else {
        crown
    };
    [
        p(width - 4., height(lower)),
        p(width, height(belt) - 4.),
        p(93., height(belt)),
        p(
            88. - cab * 16.,
            if (446. ..996.).contains(&u) {
                height(roof)
            } else {
                center + 1.
            },
        ),
        p(0., center),
    ]
}

/// Project the loft onto the ground. Integrate the area and first moment
/// of each trapezoid to find the resultant of uniform pressure.
pub fn planform() -> (f32, f32) {
    let mut area = 0.;
    let mut moment = 0.;
    for rows in SECTIONS.windows(2) {
        let a = section(rows[0], 1.)[1];
        let b = section(rows[1], 1.)[1];
        let dz = b.z - a.z;
        let strip = dz * (a.x + b.x);
        area += strip;
        moment += a.z * strip + dz * dz * (a.x + 2. * b.x) / 3.;
    }
    (area, moment / area)
}

fn panels() -> [Panel; 3] {
    let mut sides = Panel::default();
    let mut front = Panel::default();
    let mut bed = Panel::default();
    for sign in [-1., 1.] {
        for rows in SECTIONS.windows(2) {
            let [a, b] = [rows[0], rows[1]];
            let [pa, pb] = [section(a, sign), section(b, sign)];
            let reverse = sign > 0.;
            // Reverse the door decal on the far side so its lettering reads forward.
            let side_uv = |r: [f32; 6], y: f32, door: bool| {
                let u = if sign > 0. && a[0] >= 446. && b[0] <= 876. && door {
                    1322. - r[0]
                } else {
                    r[0]
                };
                Vec2::new(u / 1372., y / 524.)
            };
            let hood_uv = |r: [f32; 6], p: Vec3| {
                let y = r[5];
                let scale = if y < 95. { 4.2 } else { 4.5 };
                Vec2::new((750. - p.x * 1000. * scale) / 1500., y / 1030.)
            };
            for strip in 0..4 {
                let points = [pa[strip], pb[strip], pa[strip + 1], pb[strip + 1]];
                if strip == 0 || (strip == 2 && a[0] >= 446. && a[0] < 996.) {
                    let i = if strip == 0 { 1 } else { 2 };
                    sides.quad(
                        points,
                        [
                            side_uv(a, a[i], strip == 0),
                            side_uv(b, b[i], strip == 0),
                            side_uv(a, a[i + 1], strip == 0),
                            side_uv(b, b[i + 1], strip == 0),
                        ],
                        reverse,
                    );
                } else if (strip == 1 && a[0] >= 446.) || (strip == 2 && a[0] >= 996.) {
                    sides.quad(
                        points,
                        [
                            side_uv(a, a[2] + 11., false),
                            side_uv(b, b[2] + 11., false),
                            side_uv(a, a[2] + 1., false),
                            side_uv(b, b[2] + 1., false),
                        ],
                        reverse,
                    );
                } else if a[0] >= 943. {
                    bed.quad(points, [Vec2::ZERO; 4], reverse);
                } else {
                    front.quad(
                        points,
                        [
                            hood_uv(a, points[0]),
                            hood_uv(b, points[1]),
                            hood_uv(a, points[2]),
                            hood_uv(b, points[3]),
                        ],
                        reverse,
                    );
                }
            }
        }
        // Project the grille and lamps across the nose.
        let nose = section(SECTIONS[0], sign);
        let tail = section(SECTIONS[SECTIONS.len() - 1], sign);
        for i in 1..4 {
            let bottom = |p: Vec3| p.with_y(nose[0].y);
            let pts = [bottom(nose[i]), bottom(nose[i + 1]), nose[i], nose[i + 1]];
            let uv = pts.map(|p| {
                Vec2::new(
                    (750. - p.x * 4750.) / 1500.,
                    if p.y == nose[0].y {
                        663. / 1030.
                    } else {
                        531. / 1030.
                    },
                )
            });
            front.quad(pts, uv, sign < 0.);
            let low = |p: Vec3| p.with_y(tail[0].y);
            sides.quad(
                [low(tail[i]), low(tail[i + 1]), tail[i], tail[i + 1]],
                [
                    Vec2::new(0.958, 0.51),
                    Vec2::new(0.93, 0.48),
                    Vec2::new(0.956, 0.36),
                    Vec2::new(0.91, 0.35),
                ],
                sign > 0.,
            );
        }
    }
    [sides, front, bed]
}

pub fn bake(
    meshes: &mut Assets<Mesh>,
    images: &mut Assets<Image>,
    materials: &mut Assets<StandardMaterial>,
) -> Vec<(Mesh3d, MeshMaterial3d<StandardMaterial>)> {
    let photos: [Option<&[u8]>; 3] = [
        Some(include_bytes!("../assets/slash-side.png")),
        Some(include_bytes!("../assets/slash-front.png")),
        None,
    ];
    panels()
        .into_iter()
        .zip(photos)
        .map(|(panel, photo)| {
            let texture = photo.map(|bytes| {
                images.add(
                    Image::from_buffer(
                        bytes,
                        ImageType::Extension("png"),
                        CompressedImageFormats::NONE,
                        true,
                        ImageSampler::linear(),
                        RenderAssetUsages::default(),
                    )
                    .expect("bundled truck photograph"),
                )
            });
            let material = materials.add(StandardMaterial {
                base_color: if photo.is_some() {
                    Color::srgb(0.64, 0.64, 0.64)
                } else {
                    Color::srgb_u8(22, 26, 34)
                },
                emissive: if texture.is_some() {
                    LinearRgba::rgb(0.34, 0.34, 0.34)
                } else {
                    LinearRgba::BLACK
                },
                emissive_texture: texture.clone(),
                base_color_texture: texture,
                reflectance: 0.19,
                perceptual_roughness: 0.43,
                cull_mode: None,
                double_sided: true,
                ..default()
            });
            (Mesh3d(meshes.add(panel.mesh())), MeshMaterial3d(material))
        })
        .collect()
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn shell_geometry_and_uvs_are_valid() {
        for panel in panels() {
            assert_eq!(panel.points.len(), panel.uv.len());
            assert!(panel.points.iter().all(|p| p.is_finite()));
            assert!(
                panel
                    .uv
                    .iter()
                    .all(|uv| uv.cmpge(Vec2::ZERO).all() && uv.cmple(Vec2::ONE).all())
            );
            let (faces, remainder) = panel.triangles.as_chunks::<3>();
            assert!(remainder.is_empty());
            for face in faces {
                let [a, b, c] = face.map(|i| panel.points[i as usize]);
                assert!((b - a).cross(c - a).length() > 1e-10);
            }
        }
    }
}
