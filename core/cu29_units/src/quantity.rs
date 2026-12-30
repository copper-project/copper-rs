//! Coherent scalar access for generic numerical algorithms.

/// A quantity stored in coherent SI units. The identity survives scalar encoding.
pub trait Quantity: Copy + Default + 'static {
    type Scalar: Copy;
    /// Permanent numerator and denominator IDs. Zero denotes no denominator.
    const IDS: [u32; 2];
    /// Symbols for offline inspection, in numerator and denominator order.
    const SYMBOLS: [&'static str; 2];
    fn from_coherent(value: Self::Scalar) -> Self;
    /// Borrow a series in coherent units without converting or allocating.
    fn coherent_slice(values: &[Self]) -> &[Self::Scalar];
    fn coherent(&self) -> Self::Scalar;
    fn coherent_mut(&mut self) -> &mut Self::Scalar;
}

/// A slope in coherent units, e.g. `Per<Force, Angle>` in N/rad.
#[repr(transparent)]
#[derive(
    Clone,
    Copy,
    Default,
    PartialEq,
    PartialOrd,
    serde::Serialize,
    serde::Deserialize,
    bincode::Encode,
    bincode::Decode,
)]
#[serde(transparent)]
#[cfg_attr(feature = "reflect", derive(bevy_reflect::Reflect))]
#[cfg_attr(feature = "reflect", reflect(from_reflect = false))]
pub struct Per<N, D>(
    N,
    #[cfg_attr(feature = "reflect", reflect(ignore))] core::marker::PhantomData<D>,
);

impl<N: Quantity, D: Quantity<Scalar = N::Scalar>> Quantity for Per<N, D> {
    type Scalar = N::Scalar;
    const IDS: [u32; 2] = {
        assert!(
            N::IDS[1] == 0 && D::IDS[1] == 0,
            "Nested quotients have no portable quantity ID"
        );
        [N::IDS[0], D::IDS[0]]
    };
    const SYMBOLS: [&'static str; 2] = [N::SYMBOLS[0], D::SYMBOLS[0]];
    #[inline]
    fn from_coherent(value: Self::Scalar) -> Self {
        Self(N::from_coherent(value), core::marker::PhantomData)
    }
    #[inline]
    fn coherent_slice(values: &[Self]) -> &[Self::Scalar] {
        // SAFETY: Per is transparent over N. The shared borrow and length are unchanged.
        N::coherent_slice(unsafe {
            core::slice::from_raw_parts(values.as_ptr().cast(), values.len())
        })
    }
    #[inline]
    fn coherent(&self) -> Self::Scalar {
        self.0.coherent()
    }
    #[inline]
    fn coherent_mut(&mut self) -> &mut Self::Scalar {
        self.0.coherent_mut()
    }
}

impl<N: Quantity, D: Quantity<Scalar = N::Scalar>> core::ops::Mul<D> for Per<N, D>
where
    N: core::ops::Mul<N::Scalar, Output = N>,
{
    type Output = N;
    #[inline]
    fn mul(self, rhs: D) -> N {
        self.0 * rhs.coherent()
    }
}

impl<N: Quantity, D: Quantity<Scalar = N::Scalar>> core::fmt::Debug for Per<N, D>
where
    N::Scalar: core::fmt::Debug,
{
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        let [num, den] = Self::SYMBOLS;
        write!(f, "{:?} {num}/{den}", self.coherent())
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::si::f32::{Angle, Force};
    #[test]
    fn slope_has_scalar_encoding_and_inspectable_units() {
        let slope = Per::<Force, Angle>::from_coherent(3.);
        let cfg = bincode::config::standard();
        assert_eq!(
            bincode::encode_to_vec(slope, cfg).unwrap(),
            3_f32.to_le_bytes()
        );
        assert_eq!(alloc::format!("{slope:?}"), "3.0 N/rad");
    }
}
