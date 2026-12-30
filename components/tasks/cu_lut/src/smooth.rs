//! Fit piecewise cubic curves on the host and borrow their coefficients on a target.

use crate::{Channels, Float, Jacobian, Row};
use core::marker::PhantomData;
use cu29::units::Quantity;

/// A cubic curve with typed knots, outputs and slopes. Fitting runs on the host.
pub struct PhysicalCurve<'a, X, O, const C: usize, Q: Float = f32> {
    curve: CubicCurve<'a, Q, C>,
    marker: PhantomData<fn(X) -> O>,
}

impl<'a, X: Quantity<Scalar = Q>, O: Row<Q, C>, const C: usize, Q: Float>
    PhysicalCurve<'a, X, O, C, Q>
{
    /// Fit the coherent samples using the chosen interpolation method.
    #[cfg(feature = "std")]
    pub fn fit<M: CubicFit>(knots: &'a [X], nodes: &[O]) -> Result<Self, &'static str> {
        let values: Vec<_> = nodes.iter().map(Row::coherent).collect();
        Ok(Self {
            curve: CubicCurve::fit::<M>(X::coherent_slice(knots), &values)?,
            marker: PhantomData,
        })
    }
    /// Borrow host-generated coherent coefficients on the target.
    pub fn from_coefficients(
        knots: &'a [X],
        rows: &'a [[[Q; 4]; C]],
    ) -> Result<Self, &'static str> {
        Ok(Self {
            curve: CubicCurve::from_coefficients(X::coherent_slice(knots), rows)?,
            marker: PhantomData,
        })
    }
    pub fn coefficients(&self) -> &[[[Q; 4]; C]] {
        self.curve.coefficients()
    }
    pub fn sample(&self, point: &[X; 1], out: &mut O) -> bool {
        self.curve
            .evaluate(point[0].coherent(), &mut crate::typed::Output(out), None)
    }
    pub fn sample_with_jacobian(
        &self,
        point: &[X; 1],
        out: &mut O,
        jac: &mut Jacobian<[X; 1], O, 1, C, Q>,
    ) -> bool {
        self.curve.evaluate(
            point[0].coherent(),
            &mut crate::typed::Output(out),
            Some(&mut jac.values),
        )
    }
}
use crate::Grid;
use crate::knots;

/// Choose the knot slopes at generation time. Both methods use the same evaluator.
#[cfg(feature = "std")]
pub trait CubicFit {
    #[doc(hidden)]
    const MONOTONE: bool;
}

/// Hermite interpolation with slopes from local three-point quadratics.
/// This reproduces quadratic data on irregular grids and can overshoot.
#[cfg(feature = "std")]
pub struct Cubic;

/// Fit a smooth curve that stays between the sample values on each interval.
/// Uses piecewise cubic Hermite interpolation (PCHIP).
#[cfg(feature = "std")]
pub struct MonotoneCubic;

#[cfg(feature = "std")]
impl CubicFit for Cubic {
    const MONOTONE: bool = false;
}
#[cfg(feature = "std")]
impl CubicFit for MonotoneCubic {
    const MONOTONE: bool = true;
}

/// A function of one input with `C` outputs, each described by a cubic polynomial
/// between consecutive sample positions. The positions must increase strictly.
/// Both endpoints are included. Invalid queries leave all outputs untouched.
pub struct CubicCurve<'a, Q: Float, const C: usize> {
    x: &'a [Q],
    #[cfg(feature = "std")]
    rows: std::borrow::Cow<'a, [[[Q; 4]; C]]>,
    #[cfg(not(feature = "std"))]
    rows: &'a [[[Q; 4]; C]],
}

impl<'a, Q: Float, const C: usize> CubicCurve<'a, Q, C> {
    /// Borrow coefficients produced by [Self::coefficients] with the same knots.
    /// Checks the shape and finite values once, without fitting or allocating.
    pub fn from_coefficients(x: &'a [Q], rows: &'a [[[Q; 4]; C]]) -> Result<Self, &'static str> {
        Grid::new([knots(x)])?.bind(rows)?;
        if !rows.iter().flatten().flatten().all(|v| v.finite()) {
            return Err("Nonfinite cubic coefficient");
        }
        Ok(Self {
            x,
            #[cfg(feature = "std")]
            rows: std::borrow::Cow::Borrowed(rows),
            #[cfg(not(feature = "std"))]
            rows,
        })
    }

    /// Export one row per knot for use with [Self::from_coefficients].
    pub fn coefficients(&self) -> &[[[Q; 4]; C]] {
        #[cfg(feature = "std")]
        {
            &self.rows
        }
        #[cfg(not(feature = "std"))]
        {
            self.rows
        }
    }

    /// Evaluate the curve without computing derivatives.
    #[inline]
    pub fn sample(&self, point: &[Q; 1], out: &mut [Q; C]) -> bool {
        self.evaluate(point[0], out, None)
    }

    /// Write the value and physical derivative of each channel.
    #[inline]
    pub fn sample_with_jacobian(
        &self,
        point: &[Q; 1],
        out: &mut [Q; C],
        jacobian: &mut [[Q; 1]; C],
    ) -> bool {
        self.evaluate(point[0], out, Some(jacobian))
    }

    #[inline(always)]
    fn evaluate(
        &self,
        x: Q,
        out: &mut impl Channels<Q, C>,
        mut jacobian: Option<&mut [[Q; 1]; C]>,
    ) -> bool {
        let Some((i, t)) = knots(self.x).locate(x) else {
            return false;
        };
        // Use the terminal row for the exact last value, avoiding cancellation at t = 1.
        let (row, t) = if x == self.x[i + 1] {
            (i + 1, Q::ZERO)
        } else {
            (i, t)
        };
        out.each(|channel, value| {
            let [a, b, c, d] = self.coefficients()[row][channel];
            *value = ((d * t + c) * t + b) * t + a;
            if let Some(j) = &mut jacobian {
                j[channel][0] = (((d + d + d) * t + (c + c)) * t + b) / (self.x[i + 1] - self.x[i]);
            }
        });
        true
    }

    /// Fit each channel independently. Two knots give a straight line.
    ///
    /// ```rust
    /// use cu_lut::{CubicCurve, MonotoneCubic};
    /// let x = [0.0, 0.1, 1.0];
    /// let curve = CubicCurve::fit::<MonotoneCubic>(&x, &[[0.0], [1.0], [1.0]])?;
    /// let target = CubicCurve::from_coefficients(&x, curve.coefficients())?;
    /// let mut y = [0.0];
    /// assert!(target.sample(&[0.5], &mut y));
    /// assert_eq!(y, [1.0]);
    /// # Ok::<(), &'static str>(())
    /// ```
    #[cfg(feature = "std")]
    pub fn fit<M: CubicFit>(x: &'a [Q], nodes: &[[Q; C]]) -> Result<Self, &'static str> {
        Grid::new([knots(x)])?.bind(nodes)?;
        if !nodes.iter().flatten().all(|v| v.finite()) {
            return Err("Nonfinite cubic measurement");
        }
        let mut rows = Vec::new();
        rows.try_reserve_exact(x.len())
            .map_err(|_| "LUT allocation failed")?;
        let last = x.len() - 1;
        for (i, node) in nodes.iter().enumerate() {
            let mut row = [[Q::ZERO; 4]; C];
            for (channel, coeff) in row.iter_mut().enumerate() {
                let secant = |j: usize| {
                    let h = x[j + 1] - x[j];
                    (h, (nodes[j + 1][channel] - nodes[j][channel]) / h)
                };
                let slope = if last == 1 {
                    secant(0).1
                } else if i == 0 {
                    endpoint::<M, Q>(secant(0), secant(1))
                } else if i == last {
                    endpoint::<M, Q>(secant(last - 1), secant(last - 2))
                } else {
                    interior::<M, Q>(secant(i - 1), secant(i))
                };
                coeff[0] = node[channel];
                coeff[1] = slope;
            }
            rows.push(row);
        }

        // Hermite constraints in normalized segment coordinates, t in [0, 1].
        // The terminal row uses the preceding width for its one-sided derivative.
        for i in 0..last {
            let h = x[i + 1] - x[i];
            let (left, right) = rows.split_at_mut(i + 1);
            for (a, b) in left[i].iter_mut().zip(&mut right[0]) {
                let delta = b[0] - a[0];
                a[1] *= h;
                let l = delta - a[1];
                let r = delta - b[1] * h;
                a[2] = l + l + r;
                a[3] = Q::ZERO - l - r;
                if i + 1 == last {
                    b[1] *= h;
                }
            }
        }
        if !rows.iter().flatten().flatten().all(|v| v.finite()) {
            return Err("Nonfinite cubic coefficient");
        }
        Ok(Self {
            x,
            rows: std::borrow::Cow::Owned(rows),
        })
    }
}

// Ratio a/(a+b) for positive widths, avoiding overflow of their sum.
#[cfg(feature = "std")]
fn fraction<Q: Float>(a: Q, b: Q) -> Q {
    if a < b {
        let r = a / b;
        r / (Q::ONE + r)
    } else {
        Q::ONE / (Q::ONE + b / a)
    }
}

#[cfg(feature = "std")]
fn endpoint<M: CubicFit, Q: Float>((h, d): (Q, Q), (k, e): (Q, Q)) -> Q {
    let slope = d + fraction(h, k) * (d - e);
    if !M::MONOTONE {
        return slope;
    }
    if d == Q::ZERO || (slope > Q::ZERO) != (d > Q::ZERO) {
        return Q::ZERO;
    }
    let limit = d + d + d;
    if (d > Q::ZERO && slope > limit) || (d < Q::ZERO && slope < limit) {
        return limit;
    }
    slope
}

#[cfg(feature = "std")]
fn interior<M: CubicFit, Q: Float>((h, d): (Q, Q), (k, e): (Q, Q)) -> Q {
    let t = fraction(h, k);
    if !M::MONOTONE {
        return (Q::ONE - t) * d + t * e;
    }
    if d == Q::ZERO || e == Q::ZERO || (d > Q::ZERO) != (e > Q::ZERO) {
        return Q::ZERO;
    }
    // Weighted harmonic mean with weights proportional to 2k+h and 2h+k.
    // Scale by the smaller secant to avoid overflow in the product d*e.
    let left = Q::ONE + (Q::ONE - t);
    let right = Q::ONE + t;
    let three = Q::ONE + Q::ONE + Q::ONE;
    if (d > Q::ZERO) == (d < e) {
        d / ((left + right * (d / e)) / three)
    } else {
        e / ((left * (e / d) + right) / three)
    }
}

// Primitive comparisons and is_finite are const for both supported precisions.
macro_rules! static_curve {
    ($q:ty) => {
        impl<const C: usize> CubicCurve<'static, $q, C> {
            /// Validate host-generated rows in a static initializer.
            /// Panics on malformed shapes, nonfinite values or invalid knots.
            pub const fn from_static(x: &'static [$q], rows: &'static [[[$q; 4]; C]]) -> Self {
                assert!(C > 0 && x.len() >= 2 && x.len() == rows.len());
                let mut i = 0;
                while i < x.len() {
                    if i > 0 {
                        assert!(x[i] > x[i - 1] && (x[i] - x[i - 1]).is_finite());
                    }
                    let mut channel = 0;
                    while channel < C {
                        let mut term = 0;
                        while term < 4 {
                            assert!(rows[i][channel][term].is_finite());
                            term += 1;
                        }
                        channel += 1;
                    }
                    i += 1;
                }
                Self {
                    x,
                    #[cfg(feature = "std")]
                    rows: std::borrow::Cow::Borrowed(rows),
                    #[cfg(not(feature = "std"))]
                    rows,
                }
            }
        }
    };
}
static_curve!(f32);
static_curve!(f64);

#[cfg(test)]
#[test]
fn static_coefficients_need_no_host_fitting() {
    static CURVE: CubicCurve<f32, 1> =
        CubicCurve::<f32, 1>::from_static(&[0., 2.], &[[[1., 4., 0., 0.]], [[5., 4., 0., 0.]]]);
    let mut y = [0.];
    let mut dy = [[0.]];
    assert!(CURVE.sample_with_jacobian(&[1.5], &mut y, &mut dy));
    assert_eq!((y, dy), ([4.], [[2.]]));
    #[cfg(feature = "std")]
    assert_eq!(
        CURVE.coefficients(),
        CubicCurve::fit::<Cubic>(&[0., 2.], &[[1.], [5.]])
            .unwrap()
            .coefficients()
    );
}

#[cfg(all(test, feature = "std"))]
mod tests {
    use super::*;

    #[test]
    fn quadratic_and_its_derivative_on_irregular_knots() {
        let x = [-2_f64, -0.5, 0., 0.25, 2.];
        let nodes = x.map(|v| [v * v, 2. * v + 1.]);
        let curve = CubicCurve::fit::<Cubic>(&x, &nodes).unwrap();
        let target = CubicCurve::from_coefficients(&x, curve.coefficients()).unwrap();
        let mut out = [0.; 2];
        let mut jac = [[0.]; 2];
        for i in -32..=32 {
            let v = f64::from(i) / 16.;
            assert!(target.sample_with_jacobian(&[v], &mut out, &mut jac));
            assert!((out[0] - v * v).abs() < 1e-12);
            assert!((out[1] - (2. * v + 1.)).abs() < 1e-12);
            assert!((jac[0][0] - 2. * v).abs() < 1e-12);
            assert!((jac[1][0] - 2.).abs() < 1e-12);
        }
    }

    #[test]
    fn pchip_has_continuous_slopes_and_preserves_shape() {
        let x = [0_f64, 0.125, 1., 1.5, 3., 4.];
        let y = [0., 2., 2.5, 2.5, 0., 1.];
        let curve = CubicCurve::fit::<MonotoneCubic>(&x, &y.map(|v| [v, -v])).unwrap();
        let mut out = [0.; 2];
        let mut jac = [[0.]; 2];
        for (i, &knot) in x.iter().enumerate() {
            assert!(curve.sample_with_jacobian(&[knot], &mut out, &mut jac));
            assert_eq!(out, [y[i], -y[i]]);
            if (2..=4).contains(&i) {
                assert_eq!(jac, [[0.]; 2]);
            }
            if i == 0 {
                continue;
            }
            let h = knot - x[i - 1];
            let [_, b, c, d] = curve.coefficients()[i - 1][0];
            assert!(((b + 2. * c + 3. * d) / h - jac[0][0]).abs() < 1e-12);
            let mut prev = y[i - 1];
            for j in 1..=128 {
                let v = x[i - 1] + h * f64::from(j) / 128.;
                assert!(curve.sample(&[v], &mut out));
                assert!((prev.min(y[i])..=prev.max(y[i])).contains(&out[0]));
                assert_eq!(out[0], -out[1]);
                prev = out[0];
            }
        }
    }

    #[test]
    fn two_knots_and_invalid_queries() {
        let x = [0_f32, 2.];
        let curve = CubicCurve::fit::<MonotoneCubic>(&x, &[[1.], [5.]]).unwrap();
        let mut out = [0.];
        let mut jac = [[0.]];
        assert!(curve.sample_with_jacobian(&[1.5], &mut out, &mut jac));
        assert_eq!((out, jac), ([4.], [[2.]]));
        for point in [-0.1, 2.1, f32::NAN, f32::INFINITY] {
            assert!(!curve.sample_with_jacobian(&[point], &mut out, &mut jac));
            assert_eq!((out, jac), ([4.], [[2.]]));
        }
    }

    #[test]
    fn reject_invalid_fits_and_exports() {
        let x = [0., 1.];
        let y = [[0.], [1.]];
        assert!(CubicCurve::fit::<Cubic>(&[0., 0.], &y).is_err());
        assert!(CubicCurve::fit::<Cubic>(&x, &y[..1]).is_err());
        assert!(CubicCurve::fit::<Cubic>(&x, &[[0.], [f32::NAN]]).is_err());
        assert!(CubicCurve::from_coefficients(&x, &[[[0.; 4]; 1]]).is_err());
        assert!(CubicCurve::from_coefficients(&x, &[[[f32::INFINITY; 4]; 1]; 2]).is_err());
    }
}
