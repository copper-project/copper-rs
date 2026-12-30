//! Compare two open-loop predictions with a continuously simulated car.
use super::*;
use predictor::State;
use std::path::Path;

#[derive(Default)]
struct Errors {
    pos: f64,
    yaw: f64,
    speed: f64,
    rate: f64,
    worst: f32,
    worst_yaw: f32,
}
impl Errors {
    fn observe(&mut self, s: &State, body: EntityRef) {
        let d = s.position - body.get::<Position>().unwrap().0;
        let nose = body.get::<Rotation>().unwrap().0 * Vec3::NEG_Z;
        let predicted = s.rotation * Vec3::NEG_Z;
        let yaw = nose
            .xz()
            .perp_dot(predicted.xz())
            .atan2(nose.xz().dot(predicted.xz()));
        let v = s.velocity - body.get::<LinearVelocity>().unwrap().0;
        let rate = s.omega.y - body.get::<AngularVelocity>().unwrap().y;
        let distance = d.xz().length();
        assert!((distance + yaw + v.length() + rate).is_finite());
        self.pos += f64::from(distance).powi(2);
        self.yaw += f64::from(yaw).powi(2);
        self.speed += f64::from(v.xz().length_squared());
        self.rate += f64::from(rate).powi(2);
        self.worst_yaw = self.worst_yaw.max(yaw.abs().to_degrees());
        self.worst = self.worst.max(distance);
    }
}

const CHECKPOINTS: [usize; 4] = [25, 60, 125, 250];

fn campaign(
    pad: &mut Pad,
    tires: &tires::Tires,
    trials: usize,
) -> Result<(f32, f32), &'static str> {
    let mut max_position = 0f32;
    let mut max_yaw = 0f32;
    let aero = car::Aerodynamics::default();
    let alignment = car::Alignment::default();
    for mode in ["reversal", "powered", "unwind"] {
        let mut errors: [[Errors; 4]; 2] = Default::default();
        let mut slides = 0;
        let mut recovered = 0;
        for n in 1..=trials {
            let sign = if n % 2 == 0 { 1. } else { -1. };
            let speed = 5. + 10. * halton(n, 3);
            let steer = sign * (0.45 + 0.55 * halton(n, 5));
            let slip = if mode == "reversal" {
                0.
            } else {
                -sign * (12. + 18. * halton(n, 7))
            };
            pad.measure([
                speed,
                slip.to_radians(),
                sign * halton(n, 11) * 2.,
                steer,
                1.,
            ]);
            let body = pad.app.world().entity(pad.id);
            let car = body.get::<Car>().unwrap();
            let mut s = State {
                position: body.get::<Position>().unwrap().0,
                rotation: body.get::<Rotation>().unwrap().0,
                velocity: body.get::<LinearVelocity>().unwrap().0,
                omega: body.get::<AngularVelocity>().unwrap().0,
                motor: car.motor.clone(),
                steering: car.steering,
            };
            // Start the second prediction at static ride height, preserving
            // planar motion, heading and the complete actuator state.
            let nose = s.rotation * Vec3::NEG_Z;
            let mut level = State {
                position: s.position.with_y(pad.rest.y),
                rotation: Quat::from_rotation_y((-nose.x).atan2(-nose.z)),
                velocity: s.velocity.with_y(0.),
                omega: Vec3::Y * s.omega.y,
                motor: s.motor.clone(),
                steering: s.steering,
            };
            let mut sliding = 0;
            let mut longest = 0;
            for tick in 1..=CHECKPOINTS[3] {
                let (steer, pedal) = match mode {
                    "reversal" if tick <= 50 => (-steer, -1.),
                    "reversal" if tick <= 100 => (steer, 1.),
                    "powered" => (steer, 1.),
                    "unwind" if tick <= 50 => (-steer, 1.),
                    _ => (0., 1.),
                };
                let input = Controls { steer, pedal };
                s.tick::<{ drivetrain::MOTOR_STEPS }>(input, tires, &alignment, &aero)?;
                level.tick::<{ drivetrain::MOTOR_STEPS }>(input, tires, &alignment, &aero)?;
                pad.app.insert_resource(input);
                pad.app.update();
                let body = pad.app.world().entity(pad.id);
                let v = body.get::<Rotation>().unwrap().0.inverse()
                    * body.get::<LinearVelocity>().unwrap().0;
                let beta = v.x.atan2(-v.z).abs().to_degrees();
                if (15.0..60.0).contains(&beta) && pedal > 0. {
                    sliding += 1;
                    longest = longest.max(sliding);
                } else {
                    sliding = 0;
                }
                if tick == CHECKPOINTS[3] && longest >= 50 && beta < 5. {
                    recovered += 1;
                }
                if let Some(i) = CHECKPOINTS.iter().position(|t| *t == tick) {
                    errors[0][i].observe(&s, body);
                    errors[1][i].observe(&level, body);
                }
            }
            slides += usize::from(longest >= 50);
        }
        println!(
            "{mode}: {slides}/{trials} spent >=200 ms continuously at 15-60 deg under power, {recovered} finished below 5 deg"
        );
        for e in &errors[0] {
            max_position = max_position.max(e.worst);
            max_yaw = max_yaw.max(e.worst_yaw);
        }
        for (label, rows) in ["Full state", "Initially level"].into_iter().zip(errors) {
            println!("{label}");
            println!(
                "  ms   pos RMS(m)  max(m)  yaw RMS(deg) max(deg) velocity RMS(m/s) rate RMS(rad/s)"
            );
            for (ticks, e) in CHECKPOINTS.into_iter().zip(rows) {
                let rms = |sum: f64| (sum / trials as f64).sqrt();
                println!(
                    "{:4} {:11.5} {:8.5} {:12.4} {:8.3} {:16.5} {:15.5}",
                    ticks * 4,
                    rms(e.pos),
                    e.worst,
                    rms(e.yaw).to_degrees(),
                    e.worst_yaw,
                    rms(e.speed),
                    rms(e.rate)
                );
            }
        }
    }
    Ok((max_position, max_yaw))
}

pub(super) fn run(pad: &mut Pad, directory: &Path) -> Result<(), Box<dyn std::error::Error>> {
    let gain = std::fs::read(directory.join("gain.lut"))?;
    let traction = std::fs::read(directory.join("traction.lut"))?;
    let tires = tires::Tires::new(&gain, &traction)?;
    campaign(pad, &tires, 96)?;
    Ok(())
}

#[test]
fn chained_predictions_follow_uninterrupted_plant() {
    let [gain, traction] = tire_tables().unwrap();
    let tires = tires::Tires::new(&gain, &traction).unwrap();
    let (meters, degrees) = campaign(&mut Pad::new(), &tires, 8).unwrap();
    assert!(meters < 0.01, "worst position error {meters} m");
    assert!(degrees < 1., "worst yaw error {degrees} degrees");
}
