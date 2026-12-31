//! Host-only plots. Coordinates are normalized per panel to preserve readability
//! across unrelated SI quantities. Labels retain the coherent values and units.
use crate::{Float, Image, Linear, Policy, Row, Scalar, Table, UniformTable};
use cu_rerun::rerun::{Color, LineStrips2D, Mesh3D, Points2D, Points3D};
use cu_rerun::views::{Spatial2DView, Spatial3DView};
use cu_rerun::{Composition, entity, overlay, vertical};

type Unit = [&'static str; 2];

fn label(value: f64, [num, den]: Unit) -> String {
    if den.is_empty() {
        format!("{value:.4} {num}")
    } else {
        format!("{value:.4} {num}/{den}")
    }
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
    pub fn view(&self, name: &str, input: Option<&I>, output: Option<&O>) -> Composition<'static> {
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
    pub fn view(&self, name: &str, input: Option<&I>, output: Option<&O>) -> Composition<'static> {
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

// Retain real knot coordinates (including uneven grids) and both endpoints.
fn indices(count: u32, limit: u32) -> impl Iterator<Item = u32> {
    let n = count.min(limit);
    (0..n).map(move |i| (u64::from(i) * u64::from(count - 1) / u64::from(n - 1)) as u32)
}

pub(crate) fn plot<Q: Float, T: Scalar, M: Policy<Q, T, D>, const D: usize, const C: usize>(
    name: &str,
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
    let axis_label = |i: usize| {
        let (lo, hi) = bounds(i);
        format!("{} … {}", label(lo, axes[i]), label(hi, axes[i]))
    };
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
    vertical((0..C).map(|c| {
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
        let mut caption = format!(
            "{id}   x {}   value {} … {}",
            axis_label(0),
            label(range.0, channels[c]),
            label(range.1, channels[c])
        );
        if D > 1 {
            caption.push_str(&format!("   y {}", axis_label(1)));
        }
        for i in 2..D {
            caption.push_str(&format!(
                "   axis {i} = {}",
                label(slice[i].display_value(), axes[i])
            ));
        }
        if input.is_some() && valid.is_none() {
            caption.push_str("   out of range");
        }
        let mut layers = Vec::new();
        if D == 1 {
            let curve: Vec<_> = points.iter().map(|[x, _, v]| [*x * 2., 1. - v]).collect();
            if M::LINEAR {
                layers.push(entity::<Spatial2DView>(
                    format!("{id}_curve"),
                    LineStrips2D::new([curve.clone()]).with_colors([blue]),
                ));
            }
            layers.push(entity::<Spatial2DView>(
                format!("{id}_nodes"),
                Points2D::new(curve).with_colors([blue]).with_radii([0.008]),
            ));
            layers.push(entity::<Spatial2DView>(
                format!("{id}_scale"),
                Points2D::new([[1., -0.12]])
                    .with_labels([caption])
                    .with_show_labels(true),
            ));
        } else {
            if M::LINEAR {
                let triangles = (nx..points.len() as u32)
                    .filter(|i| i % nx != 0)
                    .flat_map(|i| [[i - nx - 1, i - nx, i], [i - nx - 1, i, i - 1]]);
                let colors = points
                    .iter()
                    .map(|p| Color::from_rgb((60. + 170. * p[2]) as u8, 100, 210));
                layers.push(entity::<Spatial3DView>(
                    format!("{id}_surface"),
                    Mesh3D::new(points.iter().copied())
                        .with_triangle_indices(triangles)
                        .with_vertex_colors(colors),
                ));
            }
            layers.push(entity::<Spatial3DView>(
                format!("{id}_nodes"),
                Points3D::new(points)
                    .with_colors([blue])
                    .with_radii([0.006]),
            ));
            layers.push(entity::<Spatial3DView>(
                format!("{id}_scale"),
                Points3D::new([[0.5, 0.5, 1.15]])
                    .with_labels([caption])
                    .with_show_labels(true),
            ));
        }
        if let Some((q, v)) = valid.zip(output) {
            let x = scale(q[0].display_value(), bounds(0));
            let z = scale(v[c].display_value(), range);
            let text = format!(
                "{} → {}",
                q.iter()
                    .zip(axes)
                    .map(|(x, u)| label(x.display_value(), u))
                    .collect::<Vec<_>>()
                    .join(", "),
                label(v[c].display_value(), channels[c])
            );
            let path = format!("{id}_query");
            layers.push(if D == 1 {
                entity::<Spatial2DView>(
                    path,
                    Points2D::new([[2. * x, 1. - z]])
                        .with_colors([orange])
                        .with_radii([0.025])
                        .with_labels([text]),
                )
            } else {
                entity::<Spatial3DView>(
                    path,
                    Points3D::new([[x, scale(q[1].display_value(), bounds(1)), z]])
                        .with_colors([orange])
                        .with_radii([0.025])
                        .with_labels([text]),
                )
            });
        }
        overlay(layers)
    }))
}
