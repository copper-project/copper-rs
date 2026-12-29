use crate::{Float, Grid, Linear, Lut, Nearest, Policy, Spacing, uniform};

/// A function sampled on a grid with `D` inputs and `C` outputs.
/// The field borrows one array of outputs per grid point.
/// Linear interpolation requires floating point values.
///
/// ```compile_fail
/// use cu_lut::{Grid,uniform};
/// let grid=Grid::new([uniform(0_f64,1.,2)]).unwrap();
/// let ids=grid.bind(&[[0_u32],[1]]).unwrap();
/// ids.sample(&[0.5], &mut [0_u32]);
/// ```
pub struct Field<'a, Q, T, const D: usize, const C: usize> {
    pub(crate) grid: &'a Grid<'a, Q, D>,
    pub(crate) nodes: &'a [[T; C]],
}
impl<Q: Float, T: Copy, const D: usize, const C: usize> Field<'_, Q, T, D, C> {
    /// Read an exact integer index without a floating point conversion.
    pub fn at(&self, index: &[u32; D], out: &mut [T; C]) -> bool {
        let mut base = 0;
        for (i, &k) in index.iter().enumerate() {
            if k as usize >= self.grid.axes[i].count() {
                return false;
            }
            base += k as usize * self.grid.strides[i];
        }
        *out = self.nodes[base];
        true
    }
    pub fn interpolate<M: Policy<Q, T, D>>(&self, point: &[Q; D], out: &mut [T; C]) -> bool {
        let Some(cell) = self.grid.locate(point) else {
            return false;
        };
        cell.apply::<M, _, C>(self, out).is_ok()
    }
    pub fn nearest(&self, point: &[Q; D], out: &mut [T; C]) -> bool {
        self.interpolate::<Nearest>(point, out)
    }
}
impl<Q: Float, const D: usize, const C: usize> Field<'_, Q, Q, D, C> {
    /// Compute outputs and their slopes with one grid search.
    /// `jacobian[channel][axis]` tells how fast one output changes as that input varies.
    /// Use the cell on the right at interior knots and the left at the upper bound.
    /// An invalid point leaves both destinations untouched.
    pub fn sample_with_jacobian(
        &self,
        point: &[Q; D],
        out: &mut [Q; C],
        jacobian: &mut [[Q; D]; C],
    ) -> bool {
        self.grid
            .locate(point)
            .is_some_and(|cell| cell.sample_with_jacobian(self, out, jacobian).is_ok())
    }

    pub fn sample(&self, point: &[Q; D], out: &mut [Q; C]) -> bool {
        self.interpolate::<Linear>(point, out)
    }
}

/// A function of one input with one output, sampled at regular intervals.
/// The first and last values correspond to the two ends of the input range.
pub struct Curve<'a> {
    axis: Spacing<'a, f32>,
    values: &'a [f32],
}
impl<'a> Lut<'a, 1, 1> {
    /// Build a curve from evenly spaced samples over the inclusive input range.
    pub const fn curve(range: core::ops::RangeInclusive<f32>, values: &'a [f32]) -> Curve<'a> {
        let min = *range.start();
        let max = *range.end();
        assert!(min < max && (max - min).is_finite());
        assert!(values.len() >= 2 && values.len() <= 1 << 24);
        let mut i = 0;
        while i < values.len() {
            assert!(values[i].is_finite());
            i += 1;
        }
        Curve {
            axis: uniform(min, max, values.len() as u32),
            values,
        }
    }
}
impl Curve<'_> {
    pub fn interpolate<M: Policy<f32, f32, 1>>(
        &self,
        point: &[f32; 1],
        out: &mut [f32; 1],
    ) -> bool {
        let Some((lower, t)) = self.axis.locate(point[0]) else {
            return false;
        };
        M::reduce(lower, &[1], &[t], |n, _| self.values[n], out);
        true
    }
    /// Evaluate the curve and the slope of its selected segment.
    pub fn sample_with_jacobian(
        &self,
        point: &[f32; 1],
        out: &mut [f32; 1],
        jacobian: &mut [[f32; 1]; 1],
    ) -> bool {
        let Some((lower, t)) = self.axis.locate(point[0]) else {
            return false;
        };
        crate::jacobian::reduce(
            lower,
            &[1],
            &[t],
            &[self.axis.width(lower)],
            |n, _| self.values[n],
            out,
            jacobian,
        );
        true
    }

    pub fn sample(&self, point: &[f32; 1], out: &mut [f32; 1]) -> bool {
        self.interpolate::<Linear>(point, out)
    }
    pub fn nearest(&self, point: &[f32; 1], out: &mut [f32; 1]) -> bool {
        self.interpolate::<Nearest>(point, out)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn literal() {
        static CURVE: Curve = Lut::curve(0.0..=2.0, &[0., 10., 30.]);
        let mut y = [0.];
        assert!(CURVE.sample(&[1.5], &mut y));
        assert_eq!(y, [20.]);
        assert!(CURVE.nearest(&[1.5], &mut y));
        assert_eq!(y, [10.]);
        let mut slope = [[0.]];
        assert!(CURVE.sample_with_jacobian(&[1.], &mut y, &mut slope));
        assert_eq!(slope, [[20.]]);
    }
    #[test]
    fn typed_grid() {
        let grid = Grid::new([uniform(0_f64, 1., 2), uniform(0., 1., 2)]).unwrap();
        assert!(grid.bind(&[[1_u32]]).is_err());
        let ids = grid.bind(&[[16777217_u32], [1], [2], [3]]).unwrap();
        let mut id = [0];
        assert!(ids.nearest(&[0.5, 0.5], &mut id));
        assert_eq!(id, [16777217]);
        assert!(!ids.at(&[0, 2], &mut id));
        assert_eq!(id, [16777217]);
        assert!(ids.at(&[1, 0], &mut id));
        assert_eq!(id, [2]);
        let data = [[1_f64], [1. + 1e-12], [2.], [3.]];
        let f = grid.bind(&data).unwrap();
        let mut out = [0.];
        assert!(f.sample(&[0., 0.5], &mut out));
        assert_eq!(out, [1. + 5e-13]);
    }
}
