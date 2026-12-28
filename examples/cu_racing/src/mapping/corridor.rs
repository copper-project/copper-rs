//! Wall measurements in the laser frame, independent of vehicle pose.
use bincode::{Decode, Encode};
use cu_hokuyo::{BEAMS, Scan};
use cu29::prelude::*;
use cu29::units::si::{f32::Length, length::meter};

#[derive(Default, Debug, Clone, Encode, Decode, serde::Serialize, serde::Deserialize, Reflect)]
pub struct Corridor {
    pub offset: Length,
    pub ahead: Length,
    pub sight: Length,
}

// No message between scans. A complete scan without walls cancels the
// speed bonus immediately, while a gap allows normal inter-scan coasting.
#[derive(Default, Debug, Clone, Encode, Decode, serde::Serialize, serde::Deserialize, Reflect)]
pub enum Observation {
    #[default]
    Lost,
    Visible(Corridor),
}

#[derive(Reflect)]
pub struct CorridorDetection;
impl Freezable for CorridorDetection {}
impl CuTask for CorridorDetection {
    type Resources<'r> = ();
    type Input<'m> = input_msg!('m, Scan, bool);
    type Output<'m> = output_msg!(Observation);
    fn new(_: Option<&ComponentConfig>, _: ()) -> CuResult<Self> {
        Ok(Self)
    }
    fn process(
        &mut self,
        _: &CuContext,
        (input, mapped): &Self::Input<'_>,
        out: &mut Self::Output<'_>,
    ) -> CuResult<()> {
        out.tov = input.tov;
        *out.payload_mut() = if mapped.payload() == Some(&true) {
            None
        } else {
            input
                .payload()
                .filter(|scan| scan.ranges_mm.len() == BEAMS)
                .map(|scan| detect(scan).map_or(Observation::Lost, Observation::Visible))
        };
        Ok(())
    }
}
pub(super) fn detect(scan: &Scan) -> Option<Corridor> {
    if scan.ranges_mm.len() != BEAMS {
        return None;
    }
    let side = |step: usize| {
        let mut samples: [u16; 9] = scan.ranges_mm[step - 4..=step + 4].try_into().unwrap();
        samples.sort_unstable();
        samples[4] as f32 * 0.001
    };
    let (l, r) = (side(900), side(180));
    // A crest can lift the scan plane clear of one border. Use the
    // near wall and nominal corridor width until both return.
    let midpoint = |left: f32, right: f32| {
        let ok = |x: f32| (0.06..2.2).contains(&x);
        match (ok(left), ok(right)) {
            (true, true) => Some((right - left) * 0.5),
            (true, false) => Some(1.2 - left),
            (false, true) => Some(right - 1.2),
            _ => None,
        }
    };
    let offset = midpoint(l, r)?;
    let ahead = midpoint(side(800) * 0.9063, side(280) * 0.9063).unwrap_or(offset);
    // Two fans at ±12° see both walls about 5.8 m away on a straight.
    let mut sight = side(492).min(side(588)) * 12_f32.to_radians().cos();
    // A straight can extend beyond the scanner range. Only actual
    // returns in the central fan shorten the preview.
    for step in [516, 540, 564] {
        let range = side(step);
        if range > 0. {
            sight = sight.min(range);
        }
    }

    Some(Corridor {
        offset: Length::new::<meter>(offset),
        ahead: Length::new::<meter>(ahead),
        sight: Length::new::<meter>(sight),
    })
}

#[test]
fn one_wall_is_enough_but_short_scans_are_not() {
    let mut scan = Scan {
        ranges_mm: vec![0; BEAMS],
    };
    for (left, right, expected) in [
        (1200, 1200, Some(0.)),
        (1000, 1400, Some(0.2)),
        (1000, 0, Some(0.2)),
        (0, 1000, Some(-0.2)),
        (0, 0, None),
    ] {
        scan.ranges_mm[896..=904].fill(left);
        scan.ranges_mm[176..=184].fill(right);
        scan.ranges_mm[900] = 6000;
        let c = detect(&scan);
        if let Some(offset) = expected {
            let c = c.unwrap();
            assert!((c.offset.value - offset).abs() < 1e-6);
            assert_eq!(c.offset, c.ahead);
        } else {
            assert!(c.is_none());
        }
    }
    scan.ranges_mm.clear();
    assert!(detect(&scan).is_none());
}
