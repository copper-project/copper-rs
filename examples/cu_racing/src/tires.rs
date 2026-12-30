//! Dry tire calibration. The lateral demand is gain times slip angle.
use cu_lut::UniformTable;
use cu29::units::Per;
use cu29::units::si::f32::{Angle, Force, Ratio};

pub type CorneringGain = Per<Ratio, Angle>;
pub type Gain<'a> = UniformTable<'a, [Force; 1], [CorneringGain; 2], 1, 2>;
pub type Traction<'a> = UniformTable<'a, [Ratio; 1], [Ratio; 1], 1, 1>;

pub struct Tires<'a> {
    pub gain: Gain<'a>,
    pub traction: Traction<'a>,
}

impl<'a> Tires<'a> {
    pub fn new(gain: &'a [u8], traction: &'a [u8]) -> Result<Self, &'static str> {
        let tables = Self {
            gain: Gain::from_bytes(gain)?,
            traction: Traction::from_bytes(traction)?,
        };
        if tables.gain.axis::<0>().0 != Force::default()
            || tables.traction.axis::<0>().0 != Ratio::default()
        {
            return Err("Tire curves must start at zero");
        }
        Ok(tables)
    }
}
