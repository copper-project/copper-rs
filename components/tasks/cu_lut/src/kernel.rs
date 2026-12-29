//! Static reduction over a located grid cell.

/// Interpolate between neighboring samples in proportion to the distance along each axis.
pub struct Linear;
/// Return the value at the closest grid point. Exact midpoints select the lower index.
pub struct Nearest;

/// A rule for computing outputs from nearby samples and the query position.
pub trait Policy<Q, T, const D: usize> {
    #[doc(hidden)]
    fn reduce<const C: usize>(
        base: usize,
        strides: &[usize; D],
        fractions: &[Q; D],
        read: impl Fn(usize, usize) -> T,
        out: &mut [T; C],
    );
}

impl<Q: crate::Float, T: Copy, const D: usize> Policy<Q, T, D> for Nearest {
    #[inline]
    fn reduce<const C: usize>(
        mut base: usize,
        strides: &[usize; D],
        fractions: &[Q; D],
        read: impl Fn(usize, usize) -> T,
        out: &mut [T; C],
    ) {
        for i in 0..D {
            base += usize::from(fractions[i] > Q::HALF) * strides[i];
        }
        for (c, value) in out.iter_mut().enumerate() {
            *value = read(base, c);
        }
    }
}

impl<Q: crate::Float, const D: usize> Policy<Q, Q, D> for Linear {
    #[inline]
    fn reduce<const C: usize>(
        base: usize,
        strides: &[usize; D],
        fractions: &[Q; D],
        read: impl Fn(usize, usize) -> Q,
        out: &mut [Q; C],
    ) {
        out.fill(Q::ZERO);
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
            for (c, value) in out.iter_mut().enumerate() {
                *value += weight * read(offset, c);
            }
        }
    }
}
