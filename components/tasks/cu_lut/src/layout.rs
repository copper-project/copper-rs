//! Map logical axes and channels to physical storage.

#[cfg(feature = "std")]
use crate::Float;
#[cfg(feature = "std")]
use crate::Grid;
#[cfg(feature = "std")]
use crate::Scalar;
#[cfg(feature = "std")]
use crate::Spacing;

/// Storage order for a grid. By default channels are adjacent and the last
/// logical axis varies fastest.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Layout<const D: usize> {
    pub(crate) order: [usize; D],
    pub(crate) planar: bool,
}

impl<const D: usize> Default for Layout<D> {
    fn default() -> Self {
        Self::fastest_first(core::array::from_fn(|i| D - 1 - i))
    }
}

impl<const D: usize> Layout<D> {
    /// List logical axes from fastest to slowest. Encoding rejects duplicate
    /// or out-of-range axis numbers before calling the generator.
    pub const fn fastest_first(order: [usize; D]) -> Self {
        Self {
            order,
            planar: false,
        }
    }

    /// Store each channel in a separate contiguous plane.
    #[must_use]
    pub const fn planar(mut self) -> Self {
        self.planar = true;
        self
    }

    // Scalar offsets are independent of the width of the stored values.
    pub(crate) const fn strides(
        &self,
        counts: [usize; D],
        channels: usize,
    ) -> Result<([usize; D], usize, usize), &'static str> {
        if D == 0 || D > 8 || channels == 0 || channels > 255 {
            return Err("Unsupported LUT dimensions");
        }
        let mut strides = [0; D];
        let mut size = if self.planar { 1 } else { channels };
        let mut i = 0;
        while i < D {
            let axis = self.order[i];
            if axis >= D || strides[axis] != 0 {
                return Err("Invalid LUT axis permutation");
            }
            if counts[axis] < 2 {
                return Err("Invalid LUT axis");
            }
            strides[axis] = size;
            let Some(next) = size.checked_mul(counts[axis]) else {
                return Err("LUT size overflow");
            };
            size = next;
            i += 1;
        }
        if self.planar {
            let Some(total) = size.checked_mul(channels) else {
                return Err("LUT size overflow");
            };
            Ok((strides, size, total))
        } else {
            Ok((strides, 1, size))
        }
    }
}

#[cfg(feature = "std")]
impl<Q: Float, const D: usize> Grid<'_, Q, D> {
    /// Measure each node once in storage order. The callback always receives
    /// coordinates in logical axis order and returns channels in logical order.
    ///
    /// ```rust
    /// use cu_lut::{Grid, Layout, uniform};
    /// let grid = Grid::new([uniform(0., 2., 3), uniform(0., 1., 2)])?;
    /// let sweep = Layout::fastest_first([0, 1]).planar();
    /// let bytes = grid.encode_with(sweep, |[x, y]| [x + y, x - y])?;
    /// # Ok::<(), &'static str>(())
    /// ```
    pub fn encode_with<T: Scalar, const C: usize>(
        &self,
        layout: Layout<D>,
        mut measure: impl FnMut([Q; D]) -> [T; C],
    ) -> Result<Vec<u8>, &'static str> {
        let counts = self.axes.map(|axis| axis.count());
        let (strides, channel_stride, total) = layout.strides(counts, C)?;
        let mut bytes = Vec::new();
        bytes.extend_from_slice(b"CULUT\x02");
        bytes.extend_from_slice(&[D as u8, C as u8, Q::TAG, T::TAG, layout.planar as u8]);
        bytes.extend(layout.order.map(|axis| axis as u8));
        for axis in self.axes {
            let count = u32::try_from(axis.count()).map_err(|_| "LUT axis too large")?;
            bytes.extend_from_slice(&count.to_le_bytes());
            match axis {
                Spacing::Uniform { min, max, .. } => {
                    bytes.push(0);
                    min.write(&mut bytes);
                    max.write(&mut bytes);
                }
                Spacing::Knots(knots) => {
                    bytes.push(1);
                    bytes
                        .try_reserve_exact(core::mem::size_of_val(knots))
                        .map_err(|_| "LUT allocation failed")?;
                    for &knot in knots {
                        knot.write(&mut bytes);
                    }
                }
            }
        }

        let width = size_of::<T>();
        let size = total.checked_mul(width).ok_or("LUT size overflow")?;
        bytes
            .try_reserve_exact(size)
            .map_err(|_| "LUT allocation failed")?;
        let header = bytes.len();
        if layout.planar {
            bytes.resize(header + size, 0);
        }
        let step = if layout.planar { 1 } else { C };
        let mut scalar = Vec::new();
        for node in 0..total / C {
            let base = node * step;
            let point =
                core::array::from_fn(|i| self.axes[i].coordinate(base / strides[i] % counts[i]));
            for (channel, value) in measure(point).into_iter().enumerate() {
                if !value.finite() {
                    return Err("Nonfinite LUT measurement");
                }
                if layout.planar {
                    let offset = header + (base + channel * channel_stride) * width;
                    scalar.clear();
                    value.write(&mut scalar);
                    bytes[offset..offset + width].copy_from_slice(&scalar);
                } else {
                    value.write(&mut bytes);
                }
            }
        }
        Ok(bytes)
    }
}
