//! Static reduction over a located grid cell.

/// Blend all neighboring nodes in logical axis order.
pub struct Linear;
/// Read one node. Exact midpoints select the lower index.
pub struct Nearest;

/// Compile-time interpolation policy.
pub trait Policy<const D: usize> {
    #[doc(hidden)]
    fn reduce<const C: usize>(
        base: usize,
        strides: &[usize; D],
        fractions: &[f32; D],
        read: impl Fn(usize, usize) -> f32,
        out: &mut [f32; C],
    );
}

impl<const D: usize> Policy<D> for Nearest {
    #[inline]
    fn reduce<const C: usize>(
        mut base: usize,
        strides: &[usize; D],
        fractions: &[f32; D],
        read: impl Fn(usize, usize) -> f32,
        out: &mut [f32; C],
    ) {
        for i in 0..D {
            base += usize::from(fractions[i] > 0.5) * strides[i];
        }
        for (c, value) in out.iter_mut().enumerate() {
            *value = read(base, c);
        }
    }
}

impl<const D: usize> Policy<D> for Linear {
    #[inline]
    fn reduce<const C: usize>(
        base: usize,
        strides: &[usize; D],
        fractions: &[f32; D],
        read: impl Fn(usize, usize) -> f32,
        out: &mut [f32; C],
    ) {
        out.fill(0.);
        for corner in 0..1usize << D {
            let mut weight = 1.;
            let mut offset = base;
            for (i, &t) in fractions.iter().enumerate() {
                if corner & (1 << i) == 0 {
                    weight *= 1. - t;
                } else {
                    weight *= t;
                    offset += strides[i];
                }
            }
            for (c, value) in out.iter_mut().enumerate() {
                *value += weight * read(offset, c);
            }
        }
    }
}
