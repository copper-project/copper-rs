//! Differentiate the multilinear weights while visiting each corner once.

use crate::Float;

// The prefix and suffix products omit one factor without ever dividing by a
// fraction. At a knot that factor can be zero even when the slope is nonzero.
pub(crate) fn reduce<Q: Float, const D: usize, const C: usize>(
    base: usize,
    strides: &[usize; D],
    fractions: &[Q; D],
    widths: &[Q; D],
    read: impl Fn(usize, usize) -> Q,
    out: &mut [Q; C],
    jacobian: &mut [[Q; D]; C],
) {
    out.fill(Q::ZERO);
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
        for (c, value) in out.iter_mut().enumerate() {
            let sample = read(offset, c);
            *value += weight * sample;
            for (derivative, &partial) in jacobian[c].iter_mut().zip(&partials) {
                *derivative += partial * sample;
            }
        }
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
