//! Static reduction over a located grid cell.

/// Write scalar contributions directly into each channel of the caller's output.
#[doc(hidden)]
pub trait Channels<T, const C: usize> {
    fn each(&mut self, visit: impl FnMut(usize, &mut T));
}

impl<T, const C: usize> Channels<T, C> for [T; C] {
    #[inline(always)]
    fn each(&mut self, mut visit: impl FnMut(usize, &mut T)) {
        for (c, value) in self.iter_mut().enumerate() {
            visit(c, value);
        }
    }
}

/// Interpolate between neighboring samples in proportion to the distance along each axis.
pub struct Linear;
/// Return the value at the closest grid point. Exact midpoints select the lower index.
pub struct Nearest;

/// Marker for coordinate-based methods on a Copper task.
pub trait Interpolation {
    #[doc(hidden)]
    const LINEAR: bool = false;
}
impl Interpolation for Linear {
    const LINEAR: bool = true;
}
impl Interpolation for Nearest {}

/// A rule for computing outputs from nearby samples and the query position.
pub trait Policy<Q, T, const D: usize>: Interpolation {
    #[doc(hidden)]
    fn reduce<const C: usize>(
        base: usize,
        strides: &[usize; D],
        fractions: &[Q; D],
        read: impl Fn(usize, usize) -> T,
        out: &mut impl Channels<T, C>,
    );
}

impl<Q: crate::Float, T: Copy, const D: usize> Policy<Q, T, D> for Nearest {
    #[inline]
    fn reduce<const C: usize>(
        mut base: usize,
        strides: &[usize; D],
        fractions: &[Q; D],
        read: impl Fn(usize, usize) -> T,
        out: &mut impl Channels<T, C>,
    ) {
        for i in 0..D {
            base += usize::from(fractions[i] > Q::HALF) * strides[i];
        }
        out.each(|c, value| {
            *value = read(base, c);
        });
    }
}

impl<Q: crate::Float, const D: usize> Policy<Q, Q, D> for Linear {
    #[inline]
    fn reduce<const C: usize>(
        base: usize,
        strides: &[usize; D],
        fractions: &[Q; D],
        read: impl Fn(usize, usize) -> Q,
        out: &mut impl Channels<Q, C>,
    ) {
        out.each(|_, value| *value = Q::ZERO);
        for corner in 0..1usize << D {
            let mut weight = Q::ONE;
            let mut offset = base;
            for (i, &t) in fractions.iter().enumerate() {
                if corner & (1 << i) == 0 {
                    weight *= Q::ONE - t;
                } else {
                    weight *= t;
                    offset += strides[i];
                }
            }
            out.each(|c, value| {
                *value += weight * read(offset, c);
            });
        }
    }
}

/// Selects the samples and weights contributed by one axis of a mixed lookup.
trait AxisPolicy {
    const SAMPLES: usize;

    /// Offset shared by every corner. Resolve single-sample axes once per query.
    #[inline(always)]
    fn base_offset<Q: crate::Float>(_fractions: &[Q], _strides: &[usize], _axis: usize) -> usize {
        0
    }

    /// Add this sample's offset and scale the corner weight.
    #[inline(always)]
    fn contribute<Q: crate::Float>(
        _fractions: &[Q],
        _strides: &[usize],
        _axis: usize,
        _sample: usize,
        _offset: &mut usize,
        _weight: &mut Q,
    ) {
    }
}

impl AxisPolicy for Linear {
    const SAMPLES: usize = 2;

    #[inline(always)]
    fn contribute<Q: crate::Float>(
        fractions: &[Q],
        strides: &[usize],
        axis: usize,
        sample: usize,
        offset: &mut usize,
        weight: &mut Q,
    ) {
        let t = fractions[axis];
        if sample == 0 {
            *weight *= Q::ONE - t;
        } else {
            *weight *= t;
            *offset += strides[axis];
        }
    }
}

impl AxisPolicy for Nearest {
    const SAMPLES: usize = 1;

    #[inline(always)]
    fn base_offset<Q: crate::Float>(fractions: &[Q], strides: &[usize], axis: usize) -> usize {
        usize::from(fractions[axis] > Q::HALF) * strides[axis]
    }
}

// Each axis has a compile-time sample count, so the compiler can fold the index arithmetic.
macro_rules! mixed {
    ($d:literal,$($a:ident:$i:literal),+) => {
        impl<$($a: AxisPolicy),+> Interpolation for ($($a,)+) {}
        impl<Q: crate::Float, $($a: AxisPolicy),+> Policy<Q, Q, $d> for ($($a,)+) {
            #[inline]
            fn reduce<const C: usize>(
                mut base: usize,
                strides: &[usize; $d],
                fractions: &[Q; $d],
                read: impl Fn(usize, usize) -> Q,
                out: &mut impl Channels<Q,C>,
            ) {
                let corners = 1usize $(* $a::SAMPLES)+;
                $(base += $a::base_offset(fractions, strides, $i);)+
                out.each(|_, value| *value=Q::ZERO);
                for corner in 0..corners {
                    // The first axis varies fastest, preserving the summation order.
                    let mut remaining = corner;
                    let mut offset = base;
                    let mut weight = Q::ONE;
                    $(
                        $a::contribute(
                            fractions, strides, $i, remaining % $a::SAMPLES,
                            &mut offset, &mut weight,
                        );
                        remaining /= $a::SAMPLES;
                    )+
                    let _ = remaining;
                    out.each(|c,value| { *value += weight * read(offset, c); });
                }
            }
        }
    };
}
mixed!(1,A:0);
mixed!(2,A:0,B:1);
mixed!(3,A:0,B:1,F:2);
mixed!(4,A:0,B:1,F:2,G:3);
mixed!(5,A:0,B:1,F:2,G:3,H:4);
mixed!(6,A:0,B:1,F:2,G:3,H:4,I:5);
mixed!(7,A:0,B:1,F:2,G:3,H:4,I:5,J:6);
mixed!(8,A:0,B:1,F:2,G:3,H:4,I:5,J:6,K:7);

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn mixed_axes_visit_only_selected_nodes_in_axis_order() {
        type Mixed = (Nearest, Linear, Nearest, Linear);
        let mut out = [0.0];
        let reads = core::cell::Cell::new(0);
        Mixed::reduce(
            0,
            &[8, 4, 2, 1],
            &[0.5, 0.25, 0.75, 0.5],
            |node, _| {
                // The first axis ties low and the third selects its upper node.
                assert_eq!(node, [2, 6, 3, 7][reads.get()]);
                reads.set(reads.get() + 1);
                node as f32
            },
            &mut out,
        );
        assert_eq!(reads.get(), 4);
        assert_eq!(out, [3.5]);
    }
}
