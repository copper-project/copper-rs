//! Compare matched planar restarts against uninterrupted two-command trials.
use super::*;
use std::path::Path;

#[derive(Default)]
struct Errors {
    squares: [f64; 6],
}

impl Errors {
    fn record(&mut self, predicted: &[f32; 13], actual: &[f32; 6]) {
        for ((sum, pred), obs) in self.squares.iter_mut().zip(predicted).zip(actual) {
            let error = f64::from(pred - obs);
            assert!(error.is_finite());
            *sum += error * error;
        }
    }

    fn report(&self, label: &str, count: usize) {
        let [x, y, yaw, u, v, rate] = self.squares.map(|s| (s / count as f64).sqrt());
        println!(
            "{label:24} {:8.4} {yaw:8.4} {u:8.4} {v:8.4} {rate:8.4}",
            x.hypot(y)
        );
    }
}

pub(super) fn run(pad: &mut Pad, directory: &Path) -> Result<(), Box<dyn std::error::Error>> {
    let bytes = std::fs::read(directory.join("skidpad.lut"))?;
    let lut = Skidpad::from_bytes(&bytes)?;
    let (min, max) = envelope();
    if lut.axis::<0>() != (min.0, max.0, COUNTS[0])
        || lut.axis::<1>() != (min.1, max.1, COUNTS[1])
        || lut.axis::<2>() != (min.2, max.2, COUNTS[2])
        || lut.axis::<3>() != (min.3, max.3, COUNTS[3])
        || lut.axis::<4>() != (min.4, max.4, COUNTS[4])
    {
        return Err("Unexpected skidpad axes".into());
    }
    let mut errors: [Errors; 7] = Default::default();
    let mut accepted = 0;
    const TRIALS: usize = 512;
    for n in 1..=TRIALS {
        let signed = |base| 2. * halton(n, base) - 1.;
        let first = pad.measure([
            9. + 5. * signed(2),
            (25. * signed(3)).to_radians(),
            3. * signed(5),
            signed(7),
            signed(11),
        ]);
        let steer = signed(13);
        let pedal = signed(17);
        // Project onto the road plane to remove pitch and roll from the restart.
        let body = pad.app.world().entity(pad.id);
        let origin = body.get::<Position>().unwrap().0;
        let frame = Quat::from_rotation_y(-first[2]);
        let velocity = frame * body.get::<LinearVelocity>().unwrap().0;
        let point = [
            velocity.x.hypot(velocity.z),
            (-velocity.x).atan2(-velocity.z),
            first[5],
            steer,
            pedal,
        ];
        let mut predicted = Response::from_coherent([0.; 13]);
        if !lut.sample(&Maneuver::from_coherent(point), &mut predicted) {
            continue;
        }
        let car = body.get::<Car>().unwrap();
        let motor = car.motor.clone();
        let steering = car.steering;

        pad.app.insert_resource(Controls { steer, pedal });
        for _ in 0..TICKS {
            pad.app.update();
        }
        let body = pad.app.world().entity(pad.id);
        let d = frame * (body.get::<Position>().unwrap().0 - origin);
        let q = body.get::<Rotation>().unwrap().0;
        let nose = frame * (q * Vec3::NEG_Z);
        let local = q.inverse() * body.get::<LinearVelocity>().unwrap().0;
        let actual = [
            -d.z,
            -d.x,
            (-nose.x).atan2(-nose.z),
            -local.z,
            -local.x,
            body.get::<AngularVelocity>().unwrap().y,
        ];
        errors[0].record(&predicted.coherent(), &actual);
        let mut current = drivetrain::Drivetrain::default();
        current.speed = -velocity.z;
        current.current = motor.current;
        let mut shafts = motor.clone();
        shafts.current = 0.;
        for (stats, (drive, angle)) in errors[1..].iter_mut().zip([
            (None, 0.),
            (Some(motor.clone()), 0.),
            (None, steering),
            (Some(current), steering),
            (Some(shafts), steering),
            (Some(motor), steering),
        ]) {
            stats.record(&pad.restart(point, drive, angle), &actual);
        }
        accepted += 1;
    }
    if accepted == 0 {
        return Err("No in-domain trials".into());
    }
    println!(
        "{accepted}/{TRIALS} in-domain transitions. RMS against uninterrupted plant at 100 ms"
    );
    println!("Retained state            pos(m) yaw(rad) u(m/s)   v(m/s)  r(rad/s)");
    for (stats, label) in errors.iter().zip([
        "LUT planar",
        "Plant planar",
        "Plant + drivetrain",
        "Plant + steering",
        "Steering + current",
        "Steering + shafts",
        "Steering + drivetrain",
    ]) {
        stats.report(label, accepted);
    }
    Ok(())
}
