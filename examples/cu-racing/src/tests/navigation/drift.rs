//! Offline actuator substitutions on matched approaches. Never feed
//! the shadow driver's commands back to the car after a substitution.
use super::*;

#[derive(Default)]
pub(super) struct Sector {
    turn: usize,
    // None keeps MPCC, zero hands off after the matched 240 ms grip entry.
    pulse: Option<usize>,
    start: Option<usize>,
    held: usize,
    streak: usize,
    peak: f32,
    valid: bool,
    speed: f32,
}

impl Sector {
    pub(super) fn sample(
        &mut self,
        crossed: Option<usize>,
        course: &crate::laguna::Course,
        trace: &[Frame],
        command: &mut Controls,
        yaw_rate: f32,
        margin: f32,
    ) -> Option<usize> {
        let apex = course.turns[self.turn - 1];
        let road = &course.road;
        let first = apex - 15;
        let last = apex
            + match self.turn {
                2 => 120,
                3 => 100,
                4 => 260,
                _ => 150,
            };
        if crossed == Some(first) {
            self.start = Some(trace.len());
        }
        let elapsed = trace.len() - self.start?;
        let frame = trace.last()?;
        let side = road[first].right.cross(road[apex + 20].right).y.signum();
        let slip = -side * frame.truth[4].to_degrees();
        self.peak = self.peak.max(slip);
        if (8.0..30.).contains(&slip) {
            self.streak += 1;
            self.held = self.held.max(self.streak);
        } else {
            self.streak = 0;
        }
        let done = crossed == Some(last);
        if margin <= 0. || elapsed > 1250 || done || slip.abs() >= 45. {
            self.speed = frame.truth[3];
            let tangent = Vec3::Y.cross(road[last].right);
            let nose = Quat::from_rotation_y(frame.truth[2]) * Vec3::NEG_Z;
            let heading = tangent.angle_between(nose).to_degrees();
            self.valid = done
                && margin > 0.08
                && heading < 10.
                && slip.abs() < 2.
                && yaw_rate.abs() < 0.3
                && self.speed > 2.;
            let entry = match self.pulse {
                None => "MPCC".to_owned(),
                Some(0) => "grip entry".to_owned(),
                Some(ticks) => format!("{} ms pulse", ticks * 4),
            };
            eprintln!(
                "T{} {entry}, {} ms, finished {done}, peak {:.1} deg, held {} ms, speed {:.2}, heading error {heading:.1}, slip {slip:.1}, yaw rate {yaw_rate:.2}, margin {margin:.3}, valid {}",
                self.turn,
                elapsed * 4,
                self.peak,
                self.held * 4,
                self.speed,
                self.valid
            );
            return Some(elapsed);
        }
        let pulse = self.pulse?;
        if pulse == 0 && elapsed < 60 {
            return None;
        }
        // Use only estimated slip and pose after the common entry trigger.
        let nav = &frame.nav;
        assert!(nav.sideslip_valid);
        let beta = nav.sideslip.get::<radian>();
        *command = if elapsed < pulse {
            Controls {
                steer: side * 0.85,
                pedal: 0.25,
            }
        } else if elapsed < pulse + 40 {
            Controls {
                steer: side * (0.25 + 3. * (side * beta + 0.2)).clamp(-0.5, 0.8),
                pedal: 0.65,
            }
        } else if beta.abs() > 0.10 {
            Controls {
                steer: (1.4 * beta).clamp(-0.5, 0.5),
                pedal: 0.2,
            }
        } else {
            let p = Vec3::new(-nav.north.get::<meter>(), 0., -nav.east.get::<meter>());
            let distance = |i: &usize| (road[*i].center - p).xz().length_squared();
            let i = (first..=last)
                .min_by(|a, b| distance(a).total_cmp(&distance(b)))
                .unwrap();
            let target =
                Quat::from_rotation_y(-nav.yaw.get::<radian>()) * (road[i + 16].center - p);
            let angle = (-0.6604 * target.x).atan2(target.xz().length_squared());
            let delta = nav.yaw.get::<radian>() - trace[trace.len() - 6].nav.yaw.get::<radian>();
            let rate = delta.sin().atan2(delta.cos()) / 0.020;
            Controls {
                steer: ((angle - 0.025 * rate) / 0.4189).clamp(-1., 1.),
                pedal: if beta.abs() > 0.05 { 0.6 } else { 1. },
            }
        };
        None
    }
}

#[test]
#[ignore = "offline corner entry sweep"]
fn powered_slide_sectors() -> CuResult<()> {
    for turn in [2, 3, 4, 5] {
        let mut grip = Sector {
            turn,
            ..Default::default()
        };
        let baseline = simulate(Scenario::Mpcc, Some(&mut grip))?;
        assert!(grip.valid);
        for pulse in [10, 20, 35, 55] {
            let mut slide = Sector {
                turn,
                pulse: Some(pulse),
                ..Default::default()
            };
            let ticks = simulate(Scenario::Mpcc, Some(&mut slide))?;
            if slide.valid && slide.held >= 25 && ticks < baseline && slide.speed >= grip.speed {
                eprintln!("T{turn} candidate gained {} ms", (baseline - ticks) * 4);
            }
        }
    }
    Ok(())
}

#[test]
#[ignore = "compare T3 entry strategies across grip seeds"]
fn t3_entry_comparison() -> CuResult<()> {
    for seed in [None, Some(7), Some(42), Some(2026)] {
        let mut baseline = None;
        for pulse in [None, Some(0), Some(20)] {
            let mut trial = Sector {
                turn: 3,
                pulse,
                ..Default::default()
            };
            let ticks = simulate(
                seed.map_or(Scenario::Mpcc, Scenario::TireLoss),
                Some(&mut trial),
            )?;
            match pulse {
                None => {
                    assert!(trial.valid);
                    baseline = Some((ticks, trial.speed));
                }
                Some(0) => assert_eq!(trial.held, 0),
                Some(_) => {
                    let (time, speed) = baseline.unwrap();
                    assert!(trial.valid && trial.held >= 25);
                    assert!(ticks < time && trial.speed > speed);
                }
            }
        }
    }
    Ok(())
}
