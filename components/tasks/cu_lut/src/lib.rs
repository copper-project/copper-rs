//! Uniform multidimensional tables backed by unaligned, immutable firmware bytes.
//! The last axis varies fastest. Each node stores C consecutive little-endian f32s.
#![cfg_attr(not(feature = "std"), no_std)]

use core::marker::PhantomData;
use cu29::prelude::*;
use cu29::reflect::ReflectTypePath;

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

/// Validated view into a raw table. Parsing checks every sample once at startup.
pub struct Lut<'a, const D: usize, const C: usize> {
    axes: [Axis; D],
    strides: [usize; D],
    data: &'a [u8],
}

fn word(bytes: &[u8]) -> [u8; 4] {
    [bytes[0], bytes[1], bytes[2], bytes[3]]
}

impl<'a, const D: usize, const C: usize> Lut<'a, D, C> {
    /// Read the version, shape and axes without alignment requirements or heap storage.
    pub fn from_bytes(bytes: &'a [u8]) -> Result<Self, &'static str> {
        if bytes.get(..6) != Some(MAGIC)
            || bytes[6..].get(..2) != Some(&[D as u8, C as u8])
            || D > 8
        {
            return Err("Unexpected LUT version or shape");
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
            strides,
            data,
        })
    }

    /// Grid bounds in input order.
    pub fn axes(&self) -> &[Axis; D] {
        &self.axes
    }

    /// Interpolate into caller storage. Invalid or out-of-domain inputs return
    /// false and leave the output untouched. No extrapolation or clamping.
    pub fn sample(&self, point: &[f32; D], output: &mut [f32; C]) -> bool {
        let mut base = 0;
        let mut fractions = [0.; D];
        for i in 0..D {
            let Axis { min, max, count } = self.axes[i];
            if !(min..=max).contains(&point[i]) {
                return false;
            }
            let pos = ((point[i] - min) / (max - min)) * (count - 1) as f32;
            let lower = (pos as usize).min(count as usize - 2);
            fractions[i] = pos - lower as f32;
            base += lower * self.strides[i];
        }
        output.fill(0.);
        for corner in 0..1usize << D {
            let mut weight = 1.;
            let mut offset = base;
            for (i, &t) in fractions.iter().enumerate() {
                if corner & (1 << i) == 0 {
                    weight *= 1. - t;
                } else {
                    weight *= t;
                    offset += self.strides[i];
                }
            }
            for value in output.iter_mut() {
                *value += weight * f32::from_le_bytes(word(&self.data[offset..]));
                offset += 4;
            }
        }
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

/// Implement with an associated constant backed by `include_bytes!`.
pub trait LutSource {
    const BYTES: &'static [u8];
}

/// Stateless Copper task. Bind the source type and dimensions in an app type alias.
#[derive(Reflect)]
#[reflect(from_reflect = false)]
pub struct CuLut<S, const D: usize, const C: usize> {
    #[reflect(ignore)]
    table: Lut<'static, D, C>,
    #[reflect(ignore)]
    source: PhantomData<fn() -> S>,
}

impl<S, const D: usize, const C: usize> Freezable for CuLut<S, D, C> {}

impl<S: LutSource + ReflectTypePath + 'static, const D: usize, const C: usize> CuTask
    for CuLut<S, D, C>
where
    [f32; D]: CuMsgPayload,
    [f32; C]: CuMsgPayload,
{
    type Resources<'r> = ();
    type Input<'m> = input_msg!([f32; D]);
    type Output<'m> = output_msg!([f32; C]);

    fn new(_: Option<&ComponentConfig>, _: ()) -> CuResult<Self> {
        Ok(Self {
            table: Lut::from_bytes(S::BYTES).map_err(CuError::from)?,
            source: PhantomData,
        })
    }

    fn process<'m>(
        &mut self,
        _: &CuContext,
        input: &Self::Input<'m>,
        output: &mut Self::Output<'m>,
    ) -> CuResult<()> {
        output.tov = input.tov;
        if !input.payload().is_some_and(|point| {
            self.table.sample(
                point,
                output.payload_mut().get_or_insert_with(Default::default),
            )
        }) {
            output.clear_payload();
        }
        Ok(())
    }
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

    #[derive(Reflect)]
    struct Gain;
    impl LutSource for Gain {
        // One axis from 0 to 1 with two nodes, mapping x to 2x.
        const BYTES: &'static [u8] =
            b"CULUT\x01\x01\x01\0\0\0\0\0\0\x80\x3f\x02\0\0\0\0\0\0\0\0\0\0\x40";
    }

    #[test]
    fn task_propagates_time_and_clears_invalid_samples() {
        let mut task = CuLut::<Gain, 1, 1>::new(None, ()).unwrap();
        let ctx = CuContext::new_with_clock();
        let mut output = CuMsg::new(None);
        for (input, expected) in [
            (Some([0.25]), Some([0.5])),
            (Some([-1.]), None),
            (Some([1.]), Some([2.])),
            (None, None),
        ] {
            let mut msg = CuMsg::new(input);
            msg.tov = Tov::Time(CuTime::from(42));
            task.process(&ctx, &msg, &mut output).unwrap();
            assert_eq!(output.payload(), expected.as_ref());
            assert_eq!(output.tov, msg.tov);
        }
    }
}
