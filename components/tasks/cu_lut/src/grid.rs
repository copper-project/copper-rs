use crate::Field;
use core::ops::{Add, AddAssign, Div, Mul, MulAssign, Sub};

/// Floating point coordinates and weights.
pub trait Float:
    Copy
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
    fn finite(self) -> bool;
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
            fn finite(self) -> bool {
                self.is_finite()
            }
        }
    };
}
float!(f32, 1 << 24);
float!(f64, u32::MAX);

/// The positions along one input axis where the function was sampled.
#[derive(Clone, Copy)]
pub enum Spacing<Q> {
    Uniform { min: Q, max: Q, count: u32 },
}

/// Inclusive equally spaced coordinates.
pub const fn uniform<Q>(min: Q, max: Q, count: u32) -> Spacing<Q> {
    Spacing::Uniform { min, max, count }
}

impl<Q: Float> Spacing<Q> {
    pub(crate) fn count(self) -> usize {
        match self {
            Self::Uniform { count, .. } => count as usize,
        }
    }
    fn validate(self) -> bool {
        match self {
            Self::Uniform { min, max, count } => {
                (2..=Q::MAX_COUNT).contains(&count) && min < max && (max - min).finite()
            }
        }
    }
    pub(crate) fn locate(self, x: Q) -> Option<(usize, Q)> {
        match self {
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
pub struct Grid<Q, const D: usize> {
    pub(crate) axes: [Spacing<Q>; D],
    pub(crate) strides: [usize; D],
    size: usize,
}

impl<Q: Float, const D: usize> Grid<Q, D> {
    pub fn new(axes: [Spacing<Q>; D]) -> Result<Self, &'static str> {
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
