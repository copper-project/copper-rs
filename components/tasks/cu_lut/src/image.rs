use crate::{Float, Layout, Linear, Lut, Nearest, Policy, Scalar, uniform};
use core::marker::PhantomData;

/// One encoded axis, with optional sample positions for uneven spacing.
#[derive(Clone, Copy)]
struct AxisView<'a, Q> {
    min: Q,
    max: Q,
    count: u32,
    knots: &'a [u8],
}

impl<Q: Float> AxisView<'_, Q> {
    // Expose static axis kinds to the optimizer for embedded tables.
    #[inline(always)]
    fn locate(self, x: Q) -> Option<(usize, Q)> {
        if self.knots.is_empty() {
            return uniform(self.min, self.max, self.count).locate(x);
        }
        if !(self.min..=self.max).contains(&x) {
            return None;
        }
        let mut low = 0;
        let mut high = self.count as usize - 1;
        while high - low > 1 {
            let mid = low + (high - low) / 2;
            if Q::read(self.knots, mid) <= x {
                low = mid;
            } else {
                high = mid;
            }
        }
        let left = Q::read(self.knots, low);
        Some((low, (x - left) / (Q::read(self.knots, high) - left)))
    }
}

/// A view of an encoded lookup table that reads samples directly from its bytes.
/// The layout determines where each grid point and output channel is stored.
pub struct Image<'a, Q, T, const D: usize, const C: usize> {
    axes: [AxisView<'a, Q>; D],
    strides: [usize; D],
    base: usize,
    channel_stride: usize,
    data: &'a [u8],
    element: PhantomData<T>,
}

impl<'a, Q: Float, T: Scalar, const D: usize, const C: usize> Image<'a, Q, T, D, C> {
    #[inline]
    fn read(&self, n: usize, c: usize) -> T {
        if self.channel_stride == 1 {
            // Whole interleaved nodes need one bounds check. A channel view has C = 1.
            T::interleaved::<C>(self.data, n / C, c)
        } else {
            T::read(self.data, n + c * self.channel_stride)
        }
    }
    pub fn at(&self, index: &[u32; D], out: &mut [T; C]) -> bool {
        self.at_into(index, out)
    }
    #[cfg(feature = "rerun")]
    pub(crate) fn coordinate(&self, axis: usize, index: u32) -> Q {
        let a = self.axes[axis];
        if !a.knots.is_empty() {
            Q::read(a.knots, index as usize)
        } else if index == a.count - 1 {
            a.max
        } else {
            a.min
                + (a.max - a.min)
                    * (Q::from_index(index as usize) / Q::from_index((a.count - 1) as usize))
        }
    }

    pub(crate) fn bounds(&self, i: usize) -> (Q, Q, u32) {
        let axis = self.axes[i];
        (axis.min, axis.max, axis.count)
    }
    pub(crate) fn at_into(&self, index: &[u32; D], out: &mut impl crate::Channels<T, C>) -> bool {
        let mut base = self.base;
        for (i, &k) in index.iter().enumerate() {
            if k >= self.axes[i].count {
                return false;
            }
            base += k as usize * self.strides[i];
        }
        out.each(|c, v| *v = self.read(base, c));
        true
    }
    #[inline(always)]
    pub fn interpolate<M: Policy<Q, T, D>>(&self, point: &[Q; D], out: &mut [T; C]) -> bool {
        self.interpolate_into::<M>(|i| point[i], out)
    }
    #[inline(always)]
    pub(crate) fn interpolate_into<M: Policy<Q, T, D>>(
        &self,
        point: impl Fn(usize) -> Q,
        out: &mut impl crate::Channels<T, C>,
    ) -> bool {
        let mut base = self.base;
        let mut fractions = [Q::ZERO; D];
        for (i, fraction) in fractions.iter_mut().enumerate() {
            let Some((lower, t)) = self.axes[i].locate(point(i)) else {
                return false;
            };
            base += lower * self.strides[i];
            *fraction = t;
        }
        M::reduce(base, &self.strides, &fractions, |n, c| self.read(n, c), out);
        true
    }
    pub fn nearest(&self, point: &[Q; D], out: &mut [T; C]) -> bool {
        self.interpolate::<Nearest>(point, out)
    }
    /// Select one channel without copying any node data.
    pub fn channel<const I: usize>(&self) -> Image<'a, Q, T, D, 1> {
        const {
            assert!(I < C);
        }
        Image {
            axes: self.axes,
            strides: self.strides,
            base: self.base + I * self.channel_stride,
            channel_stride: self.channel_stride,
            data: self.data,
            element: PhantomData,
        }
    }
    /// Keep axis A and fix every other axis at a node index in logical order.
    pub fn line<const A: usize>(
        &self,
        fixed: impl AsRef<[u32]>,
    ) -> Result<Image<'a, Q, T, 1, C>, &'static str> {
        const {
            assert!(A < D);
        }
        let fixed = fixed.as_ref();
        if fixed.len() != D - 1 {
            return Err("Expected one index per fixed axis");
        }
        let mut base = self.base;
        for (j, &k) in fixed.iter().enumerate() {
            let i = j + usize::from(j >= A);
            if k >= self.axes[i].count {
                return Err("Invalid fixed LUT index");
            }
            base += k as usize * self.strides[i];
        }
        Ok(Image {
            axes: [self.axes[A]],
            strides: [self.strides[A]],
            base,
            channel_stride: self.channel_stride,
            data: self.data,
            element: PhantomData,
        })
    }
}
impl<Q: Float, const D: usize, const C: usize> Image<'_, Q, Q, D, C> {
    /// Evaluate a typed image and its physical derivatives in logical axis order.
    /// Invalid points leave both destinations untouched.
    pub fn sample_with_jacobian(
        &self,
        point: &[Q; D],
        out: &mut [Q; C],
        jacobian: &mut [[Q; D]; C],
    ) -> bool {
        self.differentiate(|i| point[i], out, jacobian)
    }
    pub(crate) fn differentiate(
        &self,
        point: impl Fn(usize) -> Q,
        out: &mut impl crate::Channels<Q, C>,
        jacobian: &mut [[Q; D]; C],
    ) -> bool {
        let mut base = self.base;
        let mut fractions = [Q::ZERO; D];
        let mut widths = [Q::ZERO; D];
        for i in 0..D {
            let axis = self.axes[i];
            let Some((lower, t)) = axis.locate(point(i)) else {
                return false;
            };
            base += lower * self.strides[i];
            fractions[i] = t;
            widths[i] = if axis.knots.is_empty() {
                (axis.max - axis.min) / Q::from_index(axis.count as usize - 1)
            } else {
                Q::read(axis.knots, lower + 1) - Q::read(axis.knots, lower)
            };
        }
        crate::jacobian::reduce(
            base,
            &self.strides,
            &fractions,
            &widths,
            |n, c| self.read(n, c),
            out,
            jacobian,
        );
        true
    }

    #[inline]
    pub fn sample(&self, point: &[Q; D], out: &mut [Q; C]) -> bool {
        self.interpolate::<Linear>(point, out)
    }
}

impl<'a, const D: usize, const C: usize> Image<'a, f32, f32, D, C> {
    // Called only on a complete, validated image. Preserve the host's axis order.
    pub(crate) fn into_uniform(self) -> Result<Lut<'a, D, C>, &'static str> {
        if self.axes.iter().any(|axis| !axis.knots.is_empty()) || self.channel_stride != 1 {
            return Err("Expected uniform axes and interleaved channels");
        }
        Ok(Lut {
            axes: self.axes.map(|axis| crate::Axis {
                min: axis.min,
                max: axis.max,
                count: axis.count,
            }),
            strides: self.strides.map(|offset| offset / C),
            data: self.data.as_chunks::<4>().0.as_chunks::<C>().0,
        })
    }
}

impl<'a, const D: usize, const C: usize> Lut<'a, D, C> {
    /// Borrow a single channel from a uniform racing table.
    pub fn channel<const I: usize>(&self) -> Image<'a, f32, f32, D, 1> {
        self.image().channel::<I>()
    }

    /// Evaluate the table and its physical derivatives in logical axis order.
    pub fn sample_with_jacobian(
        &self,
        point: &[f32; D],
        out: &mut [f32; C],
        jacobian: &mut [[f32; D]; C],
    ) -> bool {
        self.image().sample_with_jacobian(point, out, jacobian)
    }

    pub(crate) fn image(&self) -> Image<'a, f32, f32, D, C> {
        Image {
            axes: self.axes.map(|a| AxisView {
                min: a.min,
                max: a.max,
                count: a.count,
                knots: &[],
            }),
            strides: self.strides.map(|s| s * C),
            base: 0,
            channel_stride: 1,
            data: self.data.as_flattened().as_flattened(),
            element: PhantomData,
        }
    }
}

// Slice operations and primitive conversions are const. Trait calls are not.
macro_rules! take {
    ($bytes:ident,$t:ty) => {{
        let Some((word, rest)) = $bytes.split_first_chunk::<{ size_of::<$t>() }>() else {
            return Err("Truncated LUT image");
        };
        $bytes = rest;
        <$t>::from_le_bytes(*word)
    }};
}

macro_rules! reader {
    ($q:ty)=>{
        impl<'a, T: Scalar, const D: usize, const C: usize> Image<'a, $q, T, D, C> {
            /// Validate a typed image, including its shape, axes and sample values.
            pub const fn from_bytes(mut bytes: &'a [u8]) -> Result<Self, &'static str> {
                if D == 0
                    || D > 8
                    || C == 0
                    || C > 255
                    || bytes.len() < 8
                    || !matches!(bytes, [b'C', b'U', b'L', b'U', b'T', 1 | 2, ..])
                    || bytes[6] as usize != D
                    || bytes[7] as usize != C
                {
                    return Err("Invalid LUT shape or header");
                }
                let legacy = bytes[5] == 1;
                bytes = bytes.split_at(8).1;
                let mut order = [0; D];
                let mut i = 0;
                let planar;
                if legacy {
                    if <$q>::TAG != f32::TAG || T::TAG != f32::TAG {
                        return Err("Expected f32 LUT");
                    }
                    planar = false;
                    while i < D {
                        order[i] = D - 1 - i;
                        i += 1;
                    }
                } else {
                    if take!(bytes, u8) != <$q>::TAG || take!(bytes, u8) != T::TAG {
                        return Err("Incorrect LUT scalar types");
                    }
                    planar = match take!(bytes, u8) {
                        0 => false,
                        1 => true,
                        _ => return Err("Invalid LUT layout"),
                    };
                    while i < D {
                        order[i] = take!(bytes, u8) as usize;
                        i += 1;
                    }
                }
                let mut axes = [AxisView {
                    min: 0.,
                    max: 0.,
                    count: 0,
                    knots: &[],
                }; D];
                let mut counts = [0; D];
                i = 0;
                while i < D {
                    let mut count = 0;
                    let mut kind = 0;
                    if !legacy {
                        count = take!(bytes, u32);
                        kind = take!(bytes, u8);
                    }
                    let start = bytes;
                    let min = take!(bytes, $q);
                    let mut max = take!(bytes, $q);
                    if legacy {
                        count = take!(bytes, u32);
                    }
                    if count < 2
                        || kind > 1
                        || (kind == 0 && count > <$q>::MAX_COUNT)
                        || min >= max
                        || !(max - min).is_finite()
                    {
                        return Err("Invalid LUT axis");
                    }
                    let mut knots: &[u8] = &[];
                    if kind == 1 {
                        let mut n = 2;
                        while n < count {
                            let next = take!(bytes, $q);
                            if next <= max || !(next - max).is_finite() {
                                return Err("Invalid LUT knots");
                            }
                            max = next;
                            n += 1;
                        }
                        knots = start.split_at(start.len() - bytes.len()).0;
                    }
                    axes[i] = AxisView {
                        min,
                        max,
                        count,
                        knots,
                    };
                    counts[i] = count as usize;
                    i += 1;
                }
                let layout = Layout { order, planar };
                let (strides, channel_stride, total) = match layout.strides(counts, C) {
                    Ok(v) => v,
                    Err(e) => return Err(e),
                };
                if !matches!(total.checked_mul(size_of::<T>()),Some(n) if n==bytes.len()) {
                    return Err("Invalid LUT length");
                }
                // Index whole words so large firmware images stay within the
                // compiler's const evaluation budget.
                if T::TAG == f32::TAG {
                    let words = bytes.as_chunks::<4>().0;
                    let mut n = 0;
                    while n < words.len() {
                        if !f32::from_le_bytes(words[n]).is_finite() {
                            return Err("Nonfinite LUT value");
                        }
                        n += 1;
                    }
                } else if T::TAG == f64::TAG {
                    let words = bytes.as_chunks::<8>().0;
                    let mut n = 0;
                    while n < words.len() {
                        if !f64::from_le_bytes(words[n]).is_finite() {
                            return Err("Nonfinite LUT value");
                        }
                        n += 1;
                    }
                }
                Ok(Self {
                    axes,
                    strides,
                    base: 0,
                    channel_stride,
                    data: bytes,
                    element: PhantomData,
                })
            }
        }
    };
}
reader!(f32);
reader!(f64);

#[cfg(all(test, feature = "std"))]
mod tests {
    use super::*;
    use crate::{Axis, Grid, encode, knots};
    #[test]
    fn all_permutations_and_channel_orders() {
        let grid = Grid::new([
            knots(&[0_f64, 0.25, 1.]),
            uniform(-1., 1., 3),
            uniform(0., 1., 2),
        ])
        .unwrap();
        let f = |[x, y, z]: [f64; 3]| [x + 2. * y + 4. * z, x * y + z];
        for order in [
            [0, 1, 2],
            [0, 2, 1],
            [1, 0, 2],
            [1, 2, 0],
            [2, 0, 1],
            [2, 1, 0],
        ] {
            let layout = Layout::fastest_first(order);
            for layout in [layout, layout.planar()] {
                let mut calls = 0;
                let data = grid
                    .encode_with(layout, |p| {
                        calls += 1;
                        f(p)
                    })
                    .unwrap();
                assert_eq!(calls, 18);
                let image = Image::<f64, f64, 3, 2>::from_bytes(&data).unwrap();
                let mut out = [0.; 2];
                for p in [[0., -1., 0.], [1., 1., 1.], [0.625, 0.5, 0.25]] {
                    assert!(image.sample(&p, &mut out));
                    assert_eq!(out, f(p));
                }
                let line = image.channel::<1>().line::<0>([2, 1]).unwrap();
                let mut y = [0.];
                assert!(line.sample(&[0.625], &mut y));
                assert_eq!(y, [1.625]);
                assert!(image.line::<1>([0, 2]).is_err());
                assert!(image.line::<1>([0]).is_err());
            }
        }
        for order in [[1, 1, 2], [0, 1, 3]] {
            assert!(grid.encode_with(Layout::fastest_first(order), f).is_err());
        }
    }
    #[test]
    fn validate_typed_image() {
        let grid = Grid::new([uniform(0_f32, 1., 2)]).unwrap();
        let mut data = grid
            .encode_with(Layout::default(), |_| [16_777_217_u32])
            .unwrap();
        type Ids<'a> = Image<'a, f32, u32, 1, 1>;
        for i in 0..data.len() {
            assert!(Ids::from_bytes(&data[..i]).is_err());
        }
        assert!(Image::<f32, f32, 1, 1>::from_bytes(&data).is_err());
        let ids = Ids::from_bytes(&data).unwrap();
        let mut id = [0];
        assert!(ids.nearest(&[0.25], &mut id));
        assert_eq!(id, [16_777_217]);
        data.push(0);
        assert!(Ids::from_bytes(&data).is_err());
    }
    #[test]
    fn borrow_uniform_channel() {
        let data = encode(
            [Axis {
                min: 0.,
                max: 1.,
                count: 2,
            }; 2],
            |[x, y]| [x, x + y],
        )
        .unwrap();
        let lut = Lut::<2, 2>::from_bytes(&data).unwrap();
        let line = lut.channel::<1>().line::<1>([1]).unwrap();
        let mut y = [0.];
        assert!(line.sample(&[0.5], &mut y));
        assert_eq!(y, [1.5]);
    }
}
