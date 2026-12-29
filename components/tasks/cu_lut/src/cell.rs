use crate::{Field, Float, Grid, Linear, Nearest, Policy};

/// The grid region containing a query and its fractional position along each axis.
/// Reuse it to sample several fields without searching the grid again.
pub struct Cell<'a, Q, const D: usize> {
    pub(crate) grid: &'a Grid<'a, Q, D>,
    pub(crate) base: usize,
    pub(crate) fractions: [Q; D],
}
impl<Q: Float, const D: usize> Grid<'_, Q, D> {
    pub fn locate(&self, point: &[Q; D]) -> Option<Cell<'_, Q, D>> {
        self.locate_with(|i| point[i])
    }
    #[inline]
    pub(crate) fn locate_with(&self, point: impl Fn(usize) -> Q) -> Option<Cell<'_, Q, D>> {
        let mut base = 0;
        let mut fractions = [Q::ZERO; D];
        for (i, fraction) in fractions.iter_mut().enumerate() {
            let (lower, t) = self.axes[i].locate(point(i))?;
            base += lower * self.strides[i];
            *fraction = t;
        }
        Some(Cell {
            grid: self,
            base,
            fractions,
        })
    }
}

impl<Q: Float, const D: usize> Cell<'_, Q, D> {
    pub(crate) fn apply<M: Policy<Q, T, D>, T: Copy, const C: usize>(
        &self,
        field: &Field<'_, Q, T, D, C>,
        out: &mut [T; C],
    ) -> Result<(), &'static str> {
        if !core::ptr::eq(self.grid, field.grid) {
            return Err("Field belongs to a different grid");
        }
        M::reduce(
            self.base,
            &self.grid.strides,
            &self.fractions,
            |n, c| field.nodes[n][c],
            out,
        );
        Ok(())
    }
    pub fn nearest<T: Copy, const C: usize>(
        &self,
        field: &Field<'_, Q, T, D, C>,
        out: &mut [T; C],
    ) -> Result<(), &'static str> {
        self.apply::<Nearest, _, C>(field, out)
    }
    pub fn sample<const C: usize>(
        &self,
        field: &Field<'_, Q, Q, D, C>,
        out: &mut [Q; C],
    ) -> Result<(), &'static str> {
        self.apply::<Linear, _, C>(field, out)
    }
    /// Reuse the located cell to compute values and physical partial derivatives.
    /// Rows are output channels, columns are axes in logical order.
    pub fn sample_with_jacobian<const C: usize>(
        &self,
        field: &Field<'_, Q, Q, D, C>,
        out: &mut [Q; C],
        jacobian: &mut [[Q; D]; C],
    ) -> Result<(), &'static str> {
        if !core::ptr::eq(self.grid, field.grid) {
            return Err("Field belongs to a different grid");
        }
        // Recover knot indices only for derivatives. Value-only cells keep
        // their original size and require no extra axis metadata.
        let widths = core::array::from_fn(|i| {
            let axis = self.grid.axes[i];
            axis.width((self.base / self.grid.strides[i]) % axis.count())
        });
        crate::jacobian::reduce(
            self.base,
            &self.grid.strides,
            &self.fractions,
            &widths,
            |n, c| field.nodes[n][c],
            out,
            jacobian,
        );
        Ok(())
    }

    /// The output slice must have exactly as many elements as the field has channels.
    pub fn interpolate<M: Policy<Q, Q, D>>(
        &self,
        field: &impl Blend<Q, D>,
        out: &mut [Q],
    ) -> Result<(), &'static str> {
        field.blend::<M>(self, out)
    }
}

/// A field that can interpolate its outputs at a position already located on the grid.
pub trait Blend<Q, const D: usize> {
    #[doc(hidden)]
    fn blend<M: Policy<Q, Q, D>>(
        &self,
        cell: &Cell<'_, Q, D>,
        out: &mut [Q],
    ) -> Result<(), &'static str>;
}
impl<Q: Float, const D: usize, const C: usize> Blend<Q, D> for Field<'_, Q, Q, D, C> {
    fn blend<M: Policy<Q, Q, D>>(
        &self,
        cell: &Cell<'_, Q, D>,
        out: &mut [Q],
    ) -> Result<(), &'static str> {
        cell.apply::<M, _, C>(self, out.try_into().map_err(|_| "Wrong LUT channel count")?)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{knots, uniform};
    #[test]
    fn reuse_search_and_select_plane() {
        type Flap = (Linear, Linear, Nearest);
        let axes = [
            knots(&[0.3_f64, 0.8, 1.]),
            uniform(0., 1., 2),
            uniform(0., 1., 2),
        ];
        let grid = Grid::new(axes).unwrap();
        let nodes = core::array::from_fn::<_, 12, _>(|i| [i as f64]);
        let lift = grid.bind(&nodes).unwrap();
        let mode = grid.bind(&[[7_u16]; 12]).unwrap();
        let drag = grid.bind(&[[2_f64]; 12]).unwrap();
        let point = [0.9, 0.25, 0.75];
        let cell = grid.locate(&point).unwrap();
        let mut out = [0.];
        cell.interpolate::<Flap>(&lift, &mut out).unwrap();
        let plane = Grid::new([axes[0], axes[1]]).unwrap();
        let selected = plane.bind(&[[1.], [3.], [5.], [7.], [9.], [11.]]).unwrap();
        let mut reference = [0.];
        assert!(selected.sample(&[0.9, 0.25], &mut reference));
        assert_eq!(out, reference);
        assert!(lift.interpolate::<Flap>(&point, &mut out));
        assert_eq!(out, reference);
        cell.sample(&drag, &mut out).unwrap();
        assert_eq!(out, [2.]);
        let mut id = [0];
        cell.nearest(&mode, &mut id).unwrap();
        assert_eq!(id, [7]);
        let other = Grid::new(axes).unwrap();
        assert!(cell.sample(&other.bind(&nodes).unwrap(), &mut out).is_err());
        assert_eq!(out, [2.]);
        let reads = core::cell::Cell::new(0);
        Flap::reduce(
            0,
            &[4, 2, 1],
            &[0.5, 0.25, 0.75],
            |n, _| {
                reads.set(reads.get() + 1);
                assert_eq!(n % 2, 1);
                0.
            },
            &mut out,
        );
        assert_eq!(reads.get(), 4);
    }
    #[test]
    fn reject_bad_knots_and_queries() {
        for k in [[0., 0.], [2., 1.], [0., f64::NAN], [-f64::MAX, f64::MAX]] {
            assert!(Grid::new([knots(&k)]).is_err());
        }
        let grid = Grid::new([knots(&[0., 0.25, 1.])]).unwrap();
        assert!(grid.locate(&[f64::NAN]).is_none());
        assert!(grid.locate(&[1.1]).is_none());
        for (x, i) in [(0., 0), (0.25, 1), (1., 1)] {
            assert_eq!(grid.locate(&[x]).unwrap().base, i);
        }
    }
}
