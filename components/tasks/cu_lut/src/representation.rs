//! Host-only plots. Coordinates are normalized per panel to preserve readability
//! across unrelated SI quantities. Labels retain the coherent values and units.
use crate::{Float, Image, Linear, Policy, Row, Scalar, Table, UniformTable};
use cu_rerun::rerun::components::Radius;
use cu_rerun::rerun::{Color, LineStrips2D, LineStrips3D, Mesh3D, Points2D, Points3D};
use cu_rerun::views::{Spatial2DView, Spatial3DView};
use cu_rerun::{Composition, entity, named_overlay, plot_2d, vertical};

type Unit = [&'static str; 2];

/// Plot identity and quantity names. Units come from the typed table.
pub struct PlotLabels<'a, const D: usize> {
    /// Stable path segment for the plot entities.
    pub id: &'a str,
    /// Native Rerun view title.
    pub title: &'a str,
    pub inputs: [&'a str; D],
    pub output: &'a str,
}

impl<'a, const D: usize> From<&'a str> for PlotLabels<'a, D> {
    fn from(id: &'a str) -> Self {
        Self {
            id,
            title: id,
            inputs: [""; D],
            output: "",
        }
    }
}

fn axis(name: &str, [num, den]: Unit) -> String {
    let symbol = match (num, den) {
        ("" | "1", "") => return name.to_owned(),
        (_, "") => num.to_owned(),
        _ => format!("{num}/{den}"),
    };
    if name.is_empty() {
        symbol
    } else {
        format!("{name} ({symbol})")
    }
}

fn number(value: f64) -> String {
    if value == 0. {
        return "0".into();
    }
    if !(0.01..10000.).contains(&value.abs()) {
        return format!("{value:.2e}");
    }
    format!("{value:.2}")
        .trim_end_matches('0')
        .trim_end_matches('.')
        .to_owned()
}

impl<Q: Float, T: Scalar, const D: usize, const C: usize> Image<'_, Q, T, D, C> {
    pub(crate) fn point(&self, index: &[u32; D]) -> Option<[Q; D]> {
        (0..D)
            .all(|i| index[i] < self.bounds(i).2)
            .then(|| std::array::from_fn(|i| self.coordinate(i, index[i])))
    }
}

impl<I: Row<Q, D>, O: Row<Q, C>, Q: Float, const D: usize, const C: usize>
    Table<'_, I, O, D, C, Q, Q>
{
    /// Plot each output of a linear table, optionally highlighting a typed sample.
    /// Higher axes are fixed at the query or the middle knot when unavailable.
    pub fn view<'a>(
        &self,
        name: impl Into<PlotLabels<'a, D>>,
        input: Option<&I>,
        output: Option<&O>,
    ) -> Composition<'static> {
        plot::<_, _, Linear, D, C>(
            name,
            &self.image,
            input.map(Row::coherent),
            output.map(Row::coherent),
            I::SYMBOLS,
            O::SYMBOLS,
        )
    }
}

impl<I: Row<f32, D>, O: Row<f32, C>, const D: usize, const C: usize> UniformTable<'_, I, O, D, C> {
    /// Plot a uniform calibration using the same logical axes as the fast kernel.
    pub fn view<'a>(
        &self,
        name: impl Into<PlotLabels<'a, D>>,
        input: Option<&I>,
        output: Option<&O>,
    ) -> Composition<'static> {
        plot::<_, _, Linear, D, C>(
            name,
            &self.lut.image(),
            input.map(Row::coherent),
            output.map(Row::coherent),
            I::SYMBOLS,
            O::SYMBOLS,
        )
    }
}

fn scale(x: f64, (low, high): (f64, f64)) -> f32 {
    if high == low {
        0.5
    } else {
        ((x - low) / (high - low)) as f32
    }
}

// A billboard at the query gets clipped by the surface. Use an unlit
// mesh centered at the sample so the dot stays round as the camera orbits.
fn query_dot(center: [f32; 3]) -> Mesh3D {
    const SIDES: u32 = 16;
    const RINGS: u32 = 8;
    const RADIUS: f32 = 0.022;
    let vertices = (0..=RINGS).flat_map(|ring| {
        let (r, z) = (std::f32::consts::PI * ring as f32 / RINGS as f32).sin_cos();
        (0..SIDES).map(move |side| {
            let (y, x) = (std::f32::consts::TAU * side as f32 / SIDES as f32).sin_cos();
            [
                center[0] + RADIUS * r * x,
                center[1] + RADIUS * r * y,
                center[2] + RADIUS * z,
            ]
        })
    });
    let faces = (0..RINGS * SIDES).flat_map(|i| {
        let j = if (i + 1) % SIDES == 0 {
            i + 1 - SIDES
        } else {
            i + 1
        };
        [[i, i + SIDES, j], [j, i + SIDES, j + SIDES]]
    });
    Mesh3D::new(vertices)
        .with_triangle_indices(faces)
        .with_albedo_factor(*Color::from_rgb(255, 111, 23))
}

// Project the query onto the input plane and from there to each axis.
fn query_guides([x, y, z]: [f32; 3]) -> LineStrips3D {
    let mut dashes = Vec::new();
    for (axis, length) in [x, y, z].into_iter().enumerate() {
        let count = (length.abs().min(1.) * 24.).ceil() as usize;
        for i in 0..count {
            let point = |step: f32| {
                let mut p = [x, y, 0.];
                p[axis] = length * (1. - step / count as f32);
                p
            };
            dashes.push([point(i as f32), point(i as f32 + 0.54)]);
        }
    }
    LineStrips3D::new(dashes)
        .with_colors([Color::from_rgb(255, 151, 65)])
        .with_radii([Radius::new_ui_points(0.85)])
}

// Retain real knot coordinates (including uneven grids) and both endpoints.
fn indices(count: u32, limit: u32) -> impl Iterator<Item = u32> {
    let n = count.min(limit);
    (0..n).map(move |i| (u64::from(i) * u64::from(count - 1) / u64::from(n - 1)) as u32)
}

pub(crate) fn plot<'a, Q: Float, T: Scalar, M: Policy<Q, T, D>, const D: usize, const C: usize>(
    name: impl Into<PlotLabels<'a, D>>,
    table: &Image<'_, Q, T, D, C>,
    input: Option<[Q; D]>,
    output: Option<[T; C]>,
    axes: [Unit; D],
    channels: [Unit; C],
) -> Composition<'static> {
    let valid = input.filter(|q| {
        (0..D).all(|i| {
            let (lo, hi, _) = table.bounds(i);
            (lo..=hi).contains(&q[i])
        })
    });
    let mut slice = valid
        .unwrap_or_else(|| std::array::from_fn(|i| table.coordinate(i, table.bounds(i).2 / 2)));
    let bounds = |i| {
        let (lo, hi, _) = table.bounds(i);
        (lo.display_value(), hi.display_value())
    };
    let labels = name.into();
    let name = labels.id;
    let nx = table.bounds(0).2.min(if D == 1 { 512 } else { 64 });
    let mut grid = Vec::new();
    let rows = if D == 1 {
        vec![0]
    } else {
        indices(table.bounds(1).2, 64).collect()
    };
    for j in rows {
        let y = if D > 1 {
            slice[1] = table.coordinate(1, j);
            scale(slice[1].display_value(), bounds(1))
        } else {
            0.
        };
        for i in indices(table.bounds(0).2, nx) {
            slice[0] = table.coordinate(0, i);
            let mut values = [T::default(); C];
            if table.interpolate::<M>(&slice, &mut values) {
                grid.push((scale(slice[0].display_value(), bounds(0)), y, values));
            }
        }
    }
    let blue = Color::from_rgb(92, 151, 240);
    let orange = Color::from_rgb(255, 117, 54);
    let mut panels = (0..C).map(|c| {
        let id = if C == 1 {
            name.to_owned()
        } else {
            format!("{name}_{c}")
        };
        let range = grid
            .iter()
            .map(|(_, _, v)| v[c].display_value())
            .fold((f64::INFINITY, f64::NEG_INFINITY), |(lo, hi), v| {
                (lo.min(v), hi.max(v))
            });
        let points: Vec<_> = grid
            .iter()
            .map(|&(x, y, v)| [x, y, scale(v[c].display_value(), range)])
            .collect();
        let mut title = labels.title.to_owned();
        if C > 1 {
            title.push_str(&format!(" [{}]", c + 1));
        }
        let x_axis = axis(labels.inputs[0], axes[0]);
        let value_axis = axis(labels.output, channels[c]);
        let mut layers = Vec::new();
        let tick = Color::from_rgb(178, 189, 206);
        if D == 1 {
            let (left, right) = bounds(0);
            let grid = (0..=4).flat_map(|i| {
                let t = i as f32 / 4.;
                [[[0., t], [2., t]], [[2. * t, 0.], [2. * t, 1.]]]
            });
            layers.push(entity::<Spatial2DView>(
                format!("{id}_grid"),
                LineStrips2D::new(grid)
                    .with_colors([Color::from_rgb(53, 61, 74)])
                    .with_radii([Radius::new_ui_points(0.5)]),
            ));
            layers.push(entity::<Spatial2DView>(
                format!("{id}_scale"),
                Points2D::new([
                    [-0.22, -0.09],
                    [-0.22, 0.91],
                    [0., 1.10],
                    [2., 1.10],
                    [1., 1.10],
                    [0.06, -0.34],
                ])
                .with_colors([tick])
                .with_radii([Radius::new_ui_points(0.)])
                .with_labels([
                    number(range.1),
                    number(range.0),
                    number(left),
                    number(right),
                    x_axis,
                    value_axis,
                ])
                .with_show_labels(true),
            ));
            let curve: Vec<_> = points.iter().map(|[x, _, v]| [*x * 2., 1. - v]).collect();
            if M::LINEAR {
                layers.push(entity::<Spatial2DView>(
                    format!("{id}_curve"),
                    LineStrips2D::new([curve.clone()])
                        .with_colors([blue])
                        .with_radii([Radius::new_ui_points(1.3)]),
                ));
            }
            layers.push(entity::<Spatial2DView>(
                format!("{id}_nodes"),
                Points2D::new(curve)
                    .with_colors([blue])
                    .with_radii([Radius::new_ui_points(1.8)]),
            ));
        } else {
            if M::LINEAR {
                let triangles = (nx..points.len() as u32)
                    .filter(|i| i % nx != 0)
                    .flat_map(|i| [[i - nx - 1, i - nx, i], [i - nx - 1, i, i - 1]]);
                let colors = points.iter().map(|p| {
                    Color::from_rgb(
                        (43. + 159. * p[2]) as u8,
                        (38. + 145. * p[2]) as u8,
                        (95. + 154. * p[2]) as u8,
                    )
                });
                layers.push(entity::<Spatial3DView>(
                    format!("{id}_surface"),
                    Mesh3D::new(points.iter().copied())
                        .with_triangle_indices(triangles)
                        .with_vertex_colors(colors),
                ));
                let width = nx as usize;
                let rows = points.chunks(width).map(|row| row.to_vec());
                let columns = (0..width).map(|i| {
                    points
                        .iter()
                        .skip(i)
                        .step_by(width)
                        .copied()
                        .collect::<Vec<_>>()
                });
                layers.push(entity::<Spatial3DView>(
                    format!("{id}_grid"),
                    LineStrips3D::new(rows.chain(columns))
                        .with_colors([Color::from_rgb(49, 45, 66)])
                        .with_radii([Radius::new_ui_points(0.53)]),
                ));
            }
            layers.push(entity::<Spatial3DView>(
                format!("{id}_nodes"),
                Points3D::new(points)
                    .with_colors([if M::LINEAR {
                        Color::from_rgb(225, 240, 255)
                    } else {
                        blue
                    }])
                    .with_radii([0.006]),
            ));
            layers.push(entity::<Spatial3DView>(
                format!("{id}_scale"),
                Points3D::new([
                    [0., -0.1, 0.],
                    [1., -0.1, 0.],
                    [-0.1, 1., 0.],
                    [-0.1, 0., 1.],
                ])
                .with_colors([tick])
                .with_labels([
                    format!(
                        "{} / {} / {}",
                        number(bounds(0).0),
                        number(bounds(1).0),
                        number(range.0)
                    ),
                    format!("{x_axis} {}", number(bounds(0).1)),
                    format!(
                        "{} {}",
                        axis(labels.inputs[1], axes[1]),
                        number(bounds(1).1)
                    ),
                    format!("{value_axis} {}", number(range.1)),
                ])
                .with_show_labels(true),
            ));
            for i in 2..D {
                title.push_str(&format!(
                    " · {} {}",
                    axis(labels.inputs[i], axes[i]),
                    number(slice[i].display_value())
                ));
            }
        }
        if let Some((q, v)) = valid.zip(output) {
            let x = scale(q[0].display_value(), bounds(0));
            let z = scale(v[c].display_value(), range);
            let path = format!("{id}_query");
            let marker = if D == 1 {
                let point = [2. * x, 1. - z];
                layers.push(entity::<Spatial2DView>(
                    format!("{id}_cursor"),
                    LineStrips2D::new([[[point[0], 1.], point, [0., point[1]]]])
                        .with_colors([orange])
                        .with_radii([Radius::new_ui_points(0.7)]),
                ));
                layers.push(entity::<Spatial2DView>(
                    format!("{id}_reading"),
                    Points2D::new([[1.68, -0.34]])
                        .with_colors([orange])
                        .with_radii([Radius::new_ui_points(0.)])
                        .with_labels([format!(
                            "{} → {}",
                            number(q[0].display_value()),
                            number(v[c].display_value())
                        )])
                        .with_show_labels(true),
                ));
                entity::<Spatial2DView>(
                    path,
                    Points2D::new([point])
                        .with_colors([orange])
                        .with_radii([Radius::new_ui_points(4.)]),
                )
            } else {
                let y = scale(q[1].display_value(), bounds(1));
                if M::LINEAR {
                    layers.push(entity::<Spatial3DView>(
                        format!("{id}_guides"),
                        query_guides([x, y, z]),
                    ));
                }
                entity::<Spatial3DView>(path, query_dot([x, y, z]))
            };
            layers.push(marker);
        }
        if D == 1 {
            // Leave gutters for screen-space ticks and a dedicated row for the readout.
            plot_2d(title, [-0.49, 2.16], [-0.39, 1.39], layers)
        } else {
            named_overlay(title, layers)
        }
    });
    if C == 1 {
        panels.next().unwrap()
    } else {
        vertical(panels)
    }
}
