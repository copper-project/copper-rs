//! Differentiate the multilinear weights while visiting each corner once.

use crate::{Column, Float};
use core::marker::PhantomData;
use cu29::units::{Per, Quantity};

/// A coherent derivative matrix whose partials retain the input and output units.
pub struct Jacobian<I, O, const D: usize, const C: usize, Q = f32> {
    pub(crate) values: [[Q; D]; C],
    marker: PhantomData<fn(I) -> O>,
}

impl<I, O, const D: usize, const C: usize, Q: Float> Default for Jacobian<I, O, D, C, Q> {
    fn default() -> Self {
        Self {
            values: [[Q::ZERO; D]; C],
            marker: PhantomData,
        }
    }
}

impl<I, O, const D: usize, const C: usize, Q: Float> Jacobian<I, O, D, C, Q> {
    /// Select output channel K differentiated with respect to axis A.
    pub fn partial<const K: usize, const A: usize>(&self) -> Per<O::Unit, I::Unit>
    where
        I: Column<A>,
        O: Column<K>,
        I::Unit: Quantity<Scalar = Q>,
        O::Unit: Quantity<Scalar = Q>,
    {
        const {
            assert!(K < C && A < D);
        }
        Per::from_coherent(self.values[K][A])
    }
}

// The prefix and suffix products omit one factor without ever dividing by a
// fraction. At a knot that factor can be zero even when the slope is nonzero.
pub(crate) fn reduce<Q: Float, const D: usize, const C: usize>(
    base: usize,
    strides: &[usize; D],
    fractions: &[Q; D],
    widths: &[Q; D],
    read: impl Fn(usize, usize) -> Q,
    out: &mut impl crate::Channels<Q, C>,
    jacobian: &mut [[Q; D]; C],
) {
    out.each(|_, v| *v = Q::ZERO);
    jacobian.fill([Q::ZERO; D]);
    for corner in 0..1usize << D {
        let mut offset = base;
        let mut weight = Q::ONE;
        let mut partials = [Q::ZERO; D];
        let mut factors = [Q::ZERO; D];
        for i in 0..D {
            let t = fractions[i];
            if corner & (1 << i) == 0 {
                factors[i] = Q::ONE - t;
                partials[i] = Q::ZERO - weight;
            } else {
                factors[i] = t;
                partials[i] = weight;
                offset += strides[i];
            }
            weight *= factors[i];
        }
        let mut suffix = Q::ONE;
        for i in (0..D).rev() {
            partials[i] *= suffix;
            suffix *= factors[i];
        }
        out.each(|c, value| {
            let sample = read(offset, c);
            *value += weight * sample;
            for (derivative, &partial) in jacobian[c].iter_mut().zip(&partials) {
                *derivative += partial * sample;
            }
        });
    }
    for row in jacobian {
        for (derivative, &width) in row.iter_mut().zip(widths) {
            *derivative = *derivative / width;
        }
    }
}

#[cfg(test)]
mod tests {
    #[test]
    fn each_corner_read_once_per_channel() {
        let seen = core::cell::Cell::new(0_u16);
        super::reduce(
            0,
            &[4, 2, 1],
            &[0.5; 3],
            &[1.; 3],
            |n, c| {
                let bit = 1 << (2 * n + c);
                assert_eq!(seen.get() & bit, 0);
                seen.set(seen.get() | bit);
                1.
            },
            &mut [0.; 2],
            &mut [[0.; 3]; 2],
        );
        assert_eq!(seen.get(), u16::MAX);
    }
}
