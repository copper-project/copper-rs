//! Onboard steering experiments and closed-course control.
pub mod curbs;
pub mod predictor;
pub mod track;
use cu_sensor_payloads::CuImage;
use cu29::bincode::{Decode, Encode};
use cu29::prelude::*;
use cu29::units::si::angle::radian;
use cu29::units::si::f32::{Angle, Length};
use cu29::units::si::length::meter;
use serde::{Deserialize, Serialize};

#[derive(Default, Clone, Debug, Serialize, Deserialize, Encode, Decode, Reflect)]
pub struct LaneTarget {
    pub forward: Length,
    pub left: Length,
}

#[derive(Default, Clone, Debug, Serialize, Deserialize, Encode, Decode, Reflect)]
pub struct Steering {
    /// Equivalent front wheel angle, positive left.
    pub angle: Angle,
}

/// Centered, level camera with square pixels. The road must be locally flat.
#[derive(Reflect)]
pub struct LaneDetector {
    focal_px: f32,
    height: Length,
    width: Length,
}

impl Freezable for LaneDetector {}

impl LaneDetector {
    fn detect(&self, image: &CuImage<Vec<u8>>) -> Option<LaneTarget> {
        let format = image.format;
        let width = format.width as usize;
        let stride = format.stride as usize;
        let height = format.height as usize;
        if !matches!(&format.pixel_format, b"GRAY" | b"Y800") || stride < width || width < 4 {
            return None;
        }
        // Two independent observations reject missing paint and inconsistent geometry.
        image.buffer_handle.with_inner(|bytes| {
            let center = |distance: f32| {
                let offset = (self.height.get::<meter>() * self.focal_px / distance).round();
                if offset < 1. || offset >= (height / 2) as f32 {
                    return None;
                }
                let start = (height / 2 + offset as usize).checked_mul(stride)?;
                let row = bytes.get(start..)?.get(..width)?;
                let mut transitions = row
                    .windows(2)
                    .enumerate()
                    .filter_map(|(i, p)| ((p[0] >= 200) != (p[1] >= 200)).then_some(i + 1));
                // Require two complete white stripes, with dark pavement between.
                if row[0] >= 200 || row[width - 1] >= 200 {
                    return None;
                }
                transitions.next()?;
                let left = transitions.next()?;
                let right = transitions.next()?;
                transitions.next()?;
                if transitions.next().is_some() {
                    return None;
                }
                let scale = self.height.get::<meter>() / offset;
                let measured = (right - left) as f32 * scale;
                if (measured - self.width.get::<meter>()).abs() > 0.1 * self.width.get::<meter>() {
                    return None;
                }
                let lateral = (width as f32 - left as f32 - right as f32) * 0.5 * scale;
                Some((self.focal_px * scale, lateral))
            };
            let (_, near) = center(1.6)?;
            let (forward, left) = center(2.)?;
            ((near - left).abs() < 0.2).then(|| LaneTarget {
                forward: Length::new::<meter>(forward),
                left: Length::new::<meter>(left),
            })
        })
    }
}

impl CuTask for LaneDetector {
    type Resources<'r> = ();
    type Input<'m> = input_msg!(CuImage<Vec<u8>>);
    type Output<'m> = output_msg!(LaneTarget);

    fn new(config: Option<&ComponentConfig>, _: ()) -> CuResult<Self> {
        let config = config.ok_or_else(|| CuError::from("Camera calibration required"))?;
        let positive = |key: &str| -> CuResult<f32> {
            config
                .get::<f32>(key)?
                .filter(|v| v.is_finite() && *v > 0.)
                .ok_or_else(|| CuError::from("Expected positive camera and road dimensions"))
        };
        Ok(Self {
            focal_px: positive("focal_px")?,
            height: Length::new::<meter>(positive("camera_height_m")?),
            width: Length::new::<meter>(positive("road_width_m")?),
        })
    }

    fn process(
        &mut self,
        _: &CuContext,
        input: &Self::Input<'_>,
        output: &mut Self::Output<'_>,
    ) -> CuResult<()> {
        output.tov = input.tov;
        if let Some(target) = input.payload().and_then(|image| self.detect(image)) {
            output.set_payload(target);
        } else {
            output.clear_payload();
        }
        Ok(())
    }
}

/// Geometric baseline for a front-steered car with a 330.2 mm wheelbase.
#[derive(Reflect)]
pub struct Pursuit;
impl Freezable for Pursuit {}
impl CuTask for Pursuit {
    type Resources<'r> = ();
    type Input<'m> = input_msg!(LaneTarget);
    type Output<'m> = output_msg!(Steering);

    fn new(_: Option<&ComponentConfig>, _: ()) -> CuResult<Self> {
        Ok(Self)
    }

    fn process(
        &mut self,
        ctx: &CuContext,
        input: &Self::Input<'_>,
        output: &mut Self::Output<'_>,
    ) -> CuResult<()> {
        output.tov = input.tov;
        output.clear_payload();
        let (Tov::Time(t), Some(target)) = (input.tov, input.payload()) else {
            return Ok(());
        };
        let now = ctx.now();
        if t > now || now - t > CuDuration::from_millis(80) {
            return Ok(());
        }
        let x = target.forward.get::<meter>();
        let y = target.left.get::<meter>();
        if x.is_finite() && x > 0. && y.is_finite() {
            let angle = (2. * 0.3302 * y).atan2(x * x + y * y);
            output.set_payload(Steering {
                angle: Angle::new::<radian>(angle.clamp(-0.4189, 0.4189)),
            });
        }
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use cu_sensor_payloads::CuImageBufferFormat;

    #[test]
    fn lost_or_ambiguous_paint_clears_previous_target() -> CuResult<()> {
        let ctx = CuContext::new_with_clock();
        let mut detector = LaneDetector {
            height: Length::new::<meter>(0.2),
            width: Length::new::<meter>(2.),
            focal_px: 200.,
        };
        let mut output = CuMsg::new(None);
        for (stripes, valid) in [
            (&[60, 260][..], true),
            (&[60, 140, 260], false),
            (&[60], false),
            (&[60, 200], false),
            (&[], false),
        ] {
            let mut pixels = vec![0; 320 * 180];
            for &x in stripes {
                pixels[110 * 320 + x - 4..110 * 320 + x].fill(255);
            }
            for x in [35, 285] {
                pixels[115 * 320 + x - 4..115 * 320 + x].fill(255);
            }
            let image = CuImage::new(
                CuImageBufferFormat {
                    width: 320,
                    height: 180,
                    stride: 320,
                    pixel_format: *b"GRAY",
                },
                CuHandle::new_detached(pixels),
            );
            detector.process(&ctx, &CuMsg::new(Some(image)), &mut output)?;
            assert_eq!(output.payload().is_some(), valid);
        }
        Ok(())
    }

    #[test]
    fn steering_requires_a_fresh_observation() -> CuResult<()> {
        let (ctx, clock) = CuContext::new_mock_clock();
        clock.increment(CuDuration::from_millis(100));
        let mut target = CuMsg::new(Some(LaneTarget {
            forward: Length::new::<meter>(2.),
            left: Length::new::<meter>(0.1),
        }));
        let mut output = CuMsg::new(None);
        for (time, valid) in [
            (Tov::Time(CuTime::from_millis(90)), true),
            (Tov::Time(CuTime::from_millis(19)), false),
            (Tov::Time(CuTime::from_millis(101)), false),
            (Tov::None, false),
        ] {
            target.tov = time;
            Pursuit.process(&ctx, &target, &mut output)?;
            assert_eq!(output.payload().is_some(), valid);
        }
        Ok(())
    }
}

/// Equivalent tread velocity measured at the motor before wheel slip.
#[derive(Default, Clone, Copy, Debug, Serialize, Deserialize, Encode, Decode, Reflect)]
pub struct ShaftSpeed(pub cu29::units::si::f32::Velocity);
