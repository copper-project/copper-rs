//! Dry tire calibration. Load is per wheel in newtons.
use cu_lut::Lut;

pub struct Tires<'a> {
    pub gain: Lut<'a, 1, 2>,
    pub traction: Lut<'a, 1, 1>,
}

impl<'a> Tires<'a> {
    pub fn new(gain: &'a [u8], traction: &'a [u8]) -> Result<Self, &'static str> {
        let tables = Self {
            gain: Lut::from_bytes(gain)?,
            traction: Lut::from_bytes(traction)?,
        };
        if tables.gain.axes()[0].min != 0. || tables.traction.axes()[0].min != 0. {
            return Err("Tire curves must start at zero");
        }
        Ok(tables)
    }
}
