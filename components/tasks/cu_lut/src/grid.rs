use crate::Field;
use core::ops::{Add, AddAssign, Div, Mul, MulAssign, Sub};

/// Floating point coordinates and weights.
pub trait Float:
    crate::Scalar
    + PartialOrd
    + Add<Output = Self>
    + Sub<Output = Self>
    + Div<Output = Self>
    + Mul<Output = Self>
    + AddAssign
    + MulAssign
{
    const ZERO: Self;
    const ONE: Self;
    const HALF: Self;
    const MAX_COUNT: u32;
    fn from_index(i: usize) -> Self;
    fn index(self) -> usize;
}

macro_rules! float {
    ($q:ty,$limit:expr) => {
        impl Float for $q {
            const ZERO: Self = 0.;
            const ONE: Self = 1.;
            const HALF: Self = 0.5;
            const MAX_COUNT: u32 = $limit;
            fn from_index(i: usize) -> Self {
                i as Self
            }
            fn index(self) -> usize {
                self as usize
            }
        }
    };
}
float!(f32, 1 << 24);
float!(f64, u32::MAX);

/// The positions along one input axis where the function was sampled.
#[derive(Clone, Copy)]
pub enum Spacing<'a, Q> {
    /// Explicit sample positions, which may be unevenly spaced.
    Knots(&'a [Q]),
    Uniform {
        min: Q,
        max: Q,
        count: u32,
    },
}

/// Inclusive equally spaced coordinates.
pub const fn uniform<'a, Q>(min: Q, max: Q, count: u32) -> Spacing<'a, Q> {
    Spacing::Uniform { min, max, count }
}

/// Borrow strictly increasing breakpoints, checked at grid construction.
pub const fn knots<Q>(points: &[Q]) -> Spacing<'_, Q> {
    Spacing::Knots(points)
}

impl<Q: Float> Spacing<'_, Q> {
    pub(crate) fn count(self) -> usize {
        match self {
            Self::Knots(k) => k.len(),
            Self::Uniform { count, .. } => count as usize,
        }
    }
    #[cfg(feature = "std")]
    pub(crate) fn coordinate(self, i: usize) -> Q {
        match self {
            Self::Knots(k) => k[i],
            Self::Uniform { min, max, count } => {
                let last = count as usize - 1;
                if i == last {
                    max
                } else {
                    min + (max - min) * (Q::from_index(i) / Q::from_index(last))
                }
            }
        }
    }
    pub(crate) fn width(self, lower: usize) -> Q {
        match self {
            Self::Knots(k) => k[lower + 1] - k[lower],
            Self::Uniform { min, max, count } => (max - min) / Q::from_index(count as usize - 1),
        }
    }
    fn validate(self) -> bool {
        match self {
            Self::Knots(k) => {
                k.len() >= 2
                    && k.len() <= u32::MAX as usize
                    && k.windows(2).all(|w| w[0] < w[1] && (w[1] - w[0]).finite())
            }
            Self::Uniform { min, max, count } => {
                (2..=Q::MAX_COUNT).contains(&count) && min < max && (max - min).finite()
            }
        }
    }
    #[inline(always)]
    pub(crate) fn locate(self, x: Q) -> Option<(usize, Q)> {
        match self {
            Self::Knots(k) => {
                if !(k[0]..=k[k.len() - 1]).contains(&x) {
                    return None;
                }
                let lower = (k.partition_point(|&v| v <= x) - 1).min(k.len() - 2);
                Some((lower, (x - k[lower]) / (k[lower + 1] - k[lower])))
            }
            Self::Uniform { min, max, count } => {
                if !(min..=max).contains(&x) {
                    return None;
                }
                let pos = (x - min) / (max - min) * Q::from_index(count as usize - 1);
                let lower = pos.index().min(count as usize - 2);
                Some((lower, pos - Q::from_index(lower)))
            }
        }
    }
}

/// The input coordinates of a lookup table, one axis per input.
/// Multiple fields can share these coordinates and store different outputs.
pub struct Grid<'k, Q, const D: usize> {
    pub(crate) axes: [Spacing<'k, Q>; D],
    pub(crate) strides: [usize; D],
    pub(crate) size: usize,
}

impl<'k, Q: Float, const D: usize> Grid<'k, Q, D> {
    pub fn new(axes: [Spacing<'k, Q>; D]) -> Result<Self, &'static str> {
        if !(1..=8).contains(&D) {
            return Err("Unsupported LUT dimensions");
        }
        let mut size = 1usize;
        let mut strides = [0; D];
        for (axis, stride) in axes.iter().zip(&mut strides).rev() {
            if !axis.validate() {
                return Err("Invalid LUT axis");
            }
            *stride = size;
            size = size.checked_mul(axis.count()).ok_or("LUT size overflow")?;
        }
        Ok(Self {
            axes,
            strides,
            size,
        })
    }
    /// Borrow consecutive nodes with the last axis varying fastest.
    pub fn bind<'a, T: Copy, const C: usize>(
        &'a self,
        nodes: &'a [[T; C]],
    ) -> Result<Field<'a, Q, T, D, C>, &'static str> {
        if C == 0 || nodes.len() != self.size {
            return Err("Invalid LUT field shape");
        }
        Ok(Field { grid: self, nodes })
    }
}
