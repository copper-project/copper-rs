//! Typed lookup tables and a stateless Copper task for querying them.
#![cfg_attr(not(feature = "std"), no_std)]

mod cell;
#[cfg(feature = "csv")]
mod csv;
#[cfg(feature = "csv")]
#[doc(hidden)]
pub use cu_lut_derive::encode_csv as __encode_csv;
#[cfg(feature = "csv")]
#[doc(hidden)]
pub use cu29::units::si as __si;
mod field;
mod grid;
mod image;
mod jacobian;
pub use jacobian::Jacobian;
mod kernel;
mod layout;
#[cfg(feature = "rerun")]
mod representation;
#[cfg(feature = "rerun")]
pub use representation::PlotLabels;
mod scalar;
#[cfg(feature = "smooth")]
mod smooth;
#[cfg(all(feature = "smooth", feature = "std"))]
pub use smooth::{Cubic, CubicFit, MonotoneCubic};
#[cfg(feature = "smooth")]
pub use smooth::{CubicCurve, PhysicalCurve};
mod task;
mod typed;
#[doc(hidden)]
pub use kernel::Channels;
pub use typed::{
    Axes, Column, Line, PhysicalCell, PhysicalField, PhysicalGrid, Row, Table, UniformTable,
};

pub use cell::{Blend, Cell};
pub use field::{Curve, Field};
pub use grid::{Float, Grid, Spacing, knots, uniform};
pub use image::Image;
pub use kernel::{Interpolation, Linear, Nearest, Policy};
pub use layout::Layout;
pub use scalar::Scalar;
pub use task::{CuLut, Exact, LutSource};

const MAGIC: &[u8; 6] = b"CULUT\x01";

/// Inclusive, uniformly spaced axis. At least two points are required.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Axis {
    pub min: f32,
    pub max: f32,
    pub count: u32,
}

fn layout<const D: usize, const C: usize>(
    axes: &[Axis; D],
) -> Result<([usize; D], usize), &'static str> {
    // Multilinear interpolation visits 2^D corners.
    if !(1..=8).contains(&D) || !(1..=255).contains(&C) {
        return Err("Unsupported LUT dimensions");
    }
    let mut strides = [0; D];
    let mut size = C * 4;
    for (axis, stride) in axes.iter().zip(&mut strides).rev() {
        let span = axis.max - axis.min;
        if !(2..=1 << 24).contains(&axis.count) || !span.is_finite() || span <= 0. {
            return Err("Invalid LUT axis");
        }
        *stride = size;
        size = size
            .checked_mul(axis.count as usize)
            .ok_or("LUT size overflow")?;
    }
    Ok((strides, size))
}

/// A lookup table with `D` inputs and `C` outputs borrowed from encoded bytes.
/// Parsing checks every sample once at startup.
pub struct Lut<'a, const D: usize, const C: usize> {
    axes: [Axis; D],
    strides: [usize; D],
    data: &'a [[[u8; 4]; C]],
}

fn word(bytes: &[u8]) -> [u8; 4] {
    [bytes[0], bytes[1], bytes[2], bytes[3]]
}

impl<'a, const D: usize, const C: usize> Lut<'a, D, C> {
    /// Validate an encoded table and borrow its samples without allocating.
    pub fn from_bytes(bytes: &'a [u8]) -> Result<Self, &'static str> {
        if bytes.get(..6) != Some(MAGIC)
            || bytes[6..].get(..2) != Some(&[D as u8, C as u8])
            || D > 8
        {
            return Err("Invalid LUT header or shape");
        }
        let header = bytes.get(8..8 + 12 * D).ok_or("Missing LUT axes")?;
        let axes = core::array::from_fn(|i| {
            let axis = &header[i * 12..];
            Axis {
                min: f32::from_le_bytes(word(axis)),
                max: f32::from_le_bytes(word(&axis[4..])),
                count: u32::from_le_bytes(word(&axis[8..])),
            }
        });
        let (strides, size) = layout::<D, C>(&axes)?;
        let data = &bytes[8 + header.len()..];
        if data.len() != size
            || data
                .as_chunks::<4>()
                .0
                .iter()
                .any(|v| !f32::from_le_bytes(*v).is_finite())
        {
            return Err("Invalid LUT data length or nonfinite sample");
        }
        Ok(Self {
            axes,
            strides: strides.map(|s| s / (4 * C)),
            data: data.as_chunks::<4>().0.as_chunks::<C>().0,
        })
    }

    /// Grid bounds in input order.
    pub fn axes(&self) -> &[Axis; D] {
        &self.axes
    }

    /// Read one node at integer indices in logical axis order.
    pub fn at(&self, index: &[u32; D], out: &mut [f32; C]) -> bool {
        let mut base = 0;
        for (i, &k) in index.iter().enumerate() {
            if k >= self.axes[i].count {
                return false;
            }
            base += k as usize * self.strides[i];
        }
        for (value, &bytes) in out.iter_mut().zip(&self.data[base]) {
            *value = f32::from_le_bytes(bytes);
        }
        true
    }

    /// Interpolate into caller storage. Invalid or out-of-domain inputs return
    /// false and leave the output untouched. No extrapolation or clamping.
    pub fn sample(&self, point: &[f32; D], output: &mut [f32; C]) -> bool {
        self.interpolate::<Linear>(point, output)
    }

    /// Select the nearest node, breaking midpoint ties toward the lower index.
    pub fn nearest(&self, point: &[f32; D], output: &mut [f32; C]) -> bool {
        self.interpolate::<Nearest>(point, output)
    }

    /// Specialize the query at compile time. A miss leaves output untouched.
    pub fn interpolate<M: Policy<f32, f32, D>>(
        &self,
        point: &[f32; D],
        output: &mut [f32; C],
    ) -> bool {
        self.interpolate_into::<M>(|i| point[i], output)
    }
    #[inline(always)]
    fn interpolate_into<M: Policy<f32, f32, D>>(
        &self,
        point: impl Fn(usize) -> f32,
        output: &mut impl Channels<f32, C>,
    ) -> bool {
        let mut base = 0;
        let mut fractions = [0.; D];
        for (i, fraction) in fractions.iter_mut().enumerate() {
            let x = point(i);
            let Axis { min, max, count } = self.axes[i];
            if !(min..=max).contains(&x) {
                return false;
            }
            let pos = ((x - min) / (max - min)) * (count - 1) as f32;
            let lower = (pos as usize).min(count as usize - 2);
            *fraction = pos - lower as f32;
            base += lower * self.strides[i];
        }
        M::reduce(
            base,
            &self.strides,
            &fractions,
            |offset, c| f32::from_le_bytes(self.data[offset][c]),
            output,
        );
        true
    }
}

/// Host-side generator. Visit every grid point in storage order.
#[cfg(feature = "std")]
pub fn encode<const D: usize, const C: usize>(
    axes: [Axis; D],
    mut measure: impl FnMut([f32; D]) -> [f32; C],
) -> Result<Vec<u8>, &'static str> {
    let (strides, size) = layout::<D, C>(&axes)?;
    let mut bytes = Vec::new();
    bytes
        .try_reserve_exact(size.checked_add(8 + 12 * D).ok_or("LUT size overflow")?)
        .map_err(|_| "LUT allocation failed")?;
    bytes.extend_from_slice(MAGIC);
    bytes.extend_from_slice(&[D as u8, C as u8]);
    for axis in axes {
        bytes.extend_from_slice(&axis.min.to_le_bytes());
        bytes.extend_from_slice(&axis.max.to_le_bytes());
        bytes.extend_from_slice(&axis.count.to_le_bytes());
    }
    for offset in (0..size).step_by(C * 4) {
        let point = core::array::from_fn(|i| {
            let Axis { min, max, count } = axes[i];
            let k = (offset / strides[i]) % count as usize;
            if k == count as usize - 1 {
                max
            } else {
                min + (max - min) * (k as f32 / (count - 1) as f32)
            }
        });
        for value in measure(point) {
            if !value.is_finite() {
                return Err("Nonfinite LUT measurement");
            }
            bytes.extend_from_slice(&value.to_le_bytes());
        }
    }
    Ok(bytes)
}

/// A statically validated image embedded in the application.
pub type Embedded<Q, T, const D: usize, const C: usize> = Image<'static, Q, T, D, C>;

/// Embed an asset relative to the application manifest. A malformed image,
/// wrong shape or incompatible scalar type fails const evaluation.
///
/// ```compile_fail
/// cu_lut::embed!(Wrong: [f32; 2] => [f32; 1] = "tests/data/gain.lut");
/// ```
#[macro_export]
macro_rules! embed {
    ($vis:vis $name:ident: $table:ty = $path:literal $(,)?) => {
        $crate::embed!(@typed $vis $name: $table = include_bytes!(concat!(env!("CARGO_MANIFEST_DIR"), "/", $path)));
    };
    (@typed $vis:vis $name:ident: $table:ty = $bytes:expr) => {
        $vis struct $name;
        impl $name {
            pub const TABLE: &'static $table = {
                static TABLE: $table = match <$table>::from_bytes($bytes) {
                    Ok(table) => table,
                    Err(reason) => panic!("{}", reason),
                };
                &TABLE
            };
        }
        impl $crate::LutSource for $name {
            type Table = $table;
            const TABLE: &'static Self::Table = Self::TABLE;
        }
        const _: () = { let _ = $name::TABLE; };
    };
    ($vis:vis $name:ident: [$q:ty; $d:literal] => [$t:ty; $c:literal] = $path:literal $(,)?) => {
        $crate::embed!(@bytes $vis $name: [$q; $d] => [$t; $c] =
            include_bytes!(concat!(env!("CARGO_MANIFEST_DIR"), "/", $path)));
    };
    (@bytes $vis:vis $name:ident: [$q:ty; $d:literal] => [$t:ty; $c:literal] = $bytes:expr) => {
        /// Supplies an embedded lookup table to a Copper task.
        $vis struct $name;

        impl $name {
            pub const TABLE: &'static $crate::Embedded<$q, $t, $d, $c> = {
                static TABLE: $crate::Embedded<$q, $t, $d, $c> =
                    match $crate::Embedded::<$q, $t, $d, $c>::from_bytes(
                        $bytes
                    ) {
                        Ok(table) => table,
                        Err(reason) => panic!("{}", reason),
                    };
                &TABLE
            };
        }

        impl $crate::LutSource for $name {
            type Table = $crate::Embedded<$q, $t, $d, $c>;
            const TABLE: &'static Self::Table = $name::TABLE;
        }

        const _: () = { let _ = $name::TABLE; };
    };
}

#[cfg(all(test, feature = "std"))]
mod tests {
    use super::*;

    const X: Axis = Axis {
        min: -1.,
        max: 1.,
        count: 3,
    };

    #[test]
    fn unaligned_vector_grid_interpolates_and_includes_endpoints() {
        let y = Axis {
            min: 0.,
            max: 6.,
            count: 4,
        };
        let function = |[x, y]: [f32; 2]| [x * y, x + 2. * y];
        let mut data = vec![0];
        data.extend(encode([X, y], function).unwrap());
        let lut = Lut::from_bytes(&data[1..]).unwrap();
        assert_eq!(lut.axes(), &[X, y]);
        let mut out = [0.; 2];
        assert!(lut.at(&[2, 3], &mut out));
        assert!(!lut.at(&[0, 4], &mut out));
        assert_eq!(out, function([1., 6.]));
        for point in [[-1., 0.], [1., 6.], [0., 2.], [-0.25, 3.], [0.5, 5.]] {
            assert!(lut.sample(&point, &mut out));
            assert_eq!(out, function(point));
        }
        for point in [[-1.1, 0.], [1., 6.1], [f32::NAN, 2.], [0., f32::INFINITY]] {
            assert!(!lut.sample(&point, &mut out));
            assert_eq!(out, [2.5, 10.5]);
        }
    }

    #[test]
    fn reject_bad_headers_dimensions_and_values() {
        let mut data = encode([X], |x| x).unwrap();
        for n in 0..data.len() {
            assert!(Lut::<1, 1>::from_bytes(&data[..n]).is_err());
        }
        assert!(Lut::<1, 2>::from_bytes(&data).is_err());
        assert!(Lut::<2, 1>::from_bytes(&data).is_err());
        data[20..24].copy_from_slice(&f32::NAN.to_le_bytes());
        assert!(Lut::<1, 1>::from_bytes(&data).is_err());
        assert!(encode([Axis { count: 1, ..X }], |x| x).is_err());
        assert!(encode([Axis { max: -1., ..X }], |x| x).is_err());
        assert!(encode([X], |_| [f32::INFINITY]).is_err());
        assert!(
            encode(
                [Axis {
                    count: 1 << 24,
                    ..X
                }; 8],
                |_| [0.]
            )
            .is_err()
        );
    }
}

#[cfg(all(test, feature = "std"))]
mod policy_tests {
    use super::*;
    fn check<const D: usize>() {
        let axes = [Axis {
            min: 0.,
            max: 1.,
            count: 2,
        }; D];
        let f = |p: [f32; D]| [p.iter().map(|x| 1. + x).product::<f32>()];
        let bytes = encode(axes, f).unwrap();
        let lut = Lut::from_bytes(&bytes).unwrap();
        let mut out = [0.];
        let p = core::array::from_fn(|i| if i % 2 == 0 { 0.25 } else { 0.75 });
        assert!(lut.interpolate::<Linear>(&p, &mut out));
        assert_eq!(out, f(p));
        for (x, expected) in [(0., 0.), (0.5, 0.), (0.51, 1.), (1., 1.)] {
            assert!(lut.nearest(&[x; D], &mut out));
            assert_eq!(out, f([expected; D]));
        }
        assert!(!lut.interpolate::<Nearest>(&[f32::NAN; D], &mut out));
        assert_eq!(out, f([1.; D]));
    }
    #[test]
    fn specialize_one_through_five_axes() {
        check::<1>();
        check::<2>();
        check::<3>();
        check::<4>();
        check::<5>();
    }
}
