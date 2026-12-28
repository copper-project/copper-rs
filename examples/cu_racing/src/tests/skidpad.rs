//! Isolated skidpad experiment. Only the scorer can see chassis motion.
use super::{Controls, fixture};
use bevy::prelude::Quat;
use cu_racing_driver::predictor::State;

struct Sample {
    p: Vec3,
    q: Quat,
    v: Vec3,
    omega: Vec3,
}

/// Short inertial-only trials start at rest. Quantize the same body
/// acceleration and angular rate as the simulated IMU.
#[derive(Default)]
struct PadImu {
    prev: Vec3,
    rotation: Quat,
    velocity: Vec3,
    position: Vec3,
}
impl PadImu {
    fn step(&mut self, s: &Sample) -> State {
        let quantize = |v: Vec3| (v * 1000.).round() / 1000.;
        let gyro = quantize(s.q.inverse() * s.omega);
        let force = quantize(s.q.inverse() * ((s.v - self.prev) * 250. + Vec3::Y * 9.80665));
        self.prev = s.v;
        self.rotation = (self.rotation * Quat::from_scaled_axis(gyro * 0.004)).normalize();
        self.velocity += (self.rotation * force - Vec3::Y * 9.80665) * 0.004;
        self.position += self.velocity * 0.004;
        let body = self.rotation.inverse() * self.velocity;
        let mut n = State::default();
        n.east = -self.position.z;
        n.north = -self.position.x;
        n.forward = -body.z;
        n.left = -body.x;
        let nose = self.rotation * Vec3::NEG_Z;
        n.yaw = (-nose.x).atan2(-nose.z);
        n
    }
}

use avian3d::prelude::{AngularVelocity, LinearVelocity, Position, Rotation};
use bevy::prelude::{App, Entity, Vec3};
use cu_racing_driver::{predictor::Forecast, track::Drive};
use cu29::prelude::*;
use cu29::units::si::{angle::radian, f32::Angle};

fn advance_pad(app: &mut App, id: Entity) -> Sample {
    app.update();
    let car = app.world().entity(id);
    Sample {
        p: car.get::<Position>().unwrap().0,
        q: car.get::<Rotation>().unwrap().0,
        v: car.get::<LinearVelocity>().unwrap().0,
        omega: car.get::<AngularVelocity>().unwrap().0,
    }
}

fn recover(slip: f32) -> (f32, f32) {
    ((slip * 1.4).clamp(-0.5, 0.5), 0.2)
}

fn request(tick: usize, side: f32, nav: &State) -> Drive {
    let speed = nav.forward;

    let slip = nav.slip() * side;
    let (steer, pedal) = match tick {
        0..500 => (0., (0.05 + 0.8 * (6.5 - speed)).clamp(0., 0.5)),
        500..575 => (0.85, 0.25),
        575..640 => ((0.25 + 3. * (slip + 0.2)).clamp(-0.5, 0.8), 0.4),
        _ => recover(slip),
    };
    Drive {
        angle: Angle::new::<radian>(steer * side * 0.4189),
        pedal,
    }
}

#[test]
fn controlled_slide() -> CuResult<()> {
    for seed in [None, Some(42), Some(2026)] {
        for side in [-1., 1.] {
            let (mut app, id) = fixture();
            app.insert_resource(crate::grip::Grip(seed));
            let mut rig = PadImu::default();
            let mut queue = [Controls::default(); 3];
            let mut peak = 0f32;
            let mut held = 0;
            let mut distance = 0.;
            let mut entry = 0.;
            let mut forecast = Forecast::default();
            let mut hold = Forecast::default();
            let mut errors = [[0f32; 2]; 2];
            let mut yaw = None;
            for step in 0..=1250 {
                app.insert_resource(queue[step % 3]);
                let sample = advance_pad(&mut app, id);
                let Sample { p, q, v, omega, .. } = sample;
                let nav = rig.step(&sample);
                if step < 510 {
                    continue;
                }

                let tick = step - 510;
                let input = request(tick, side, &nav);
                queue[step % 3] = Controls {
                    steer: input.angle.get::<radian>() / 0.4189,
                    pedal: input.pedal,
                };
                // Start one rollout at slide hold and one at release.
                // Replay issued commands without further pose updates.
                if tick <= 640 {
                    forecast.state.observe(&nav, yaw);
                    yaw = Some(nav.yaw);
                }
                if tick == 575 {
                    hold = forecast.clone();
                }
                let body = q.inverse() * v;
                let slip = side * body.x.atan2(-body.z).to_degrees();
                if tick == 500 {
                    entry = v.length();
                }
                if tick >= 500 {
                    peak = peak.max(slip);
                }
                if (575..640).contains(&tick) && (8.0..30.).contains(&slip) {
                    held += 1;
                }
                if tick > 640 {
                    distance += v.length() * 0.004;
                }
                for (k, (model, start)) in [(&hold.state, 575), (&forecast.state, 640)]
                    .into_iter()
                    .enumerate()
                {
                    if tick > start {
                        let predicted = -side * model.slip().to_degrees();
                        errors[k][0] = errors[k][0].max((slip - predicted).abs());
                        errors[k][1] =
                            errors[k][1].max((model.east + p.z).hypot(model.north + p.x));
                    }
                }
                if tick >= 575 {
                    hold.issue(input);
                }
                if tick == 740 {
                    eprintln!(
                        "pad {seed:?} {side} entry {entry} peak {peak} held {held} recovery {distance} m slip {slip} rate {} exit {} max errors [degrees, meters] from hold and release {errors:?}",
                        omega.y,
                        v.length()
                    );
                    assert!((6.4..6.6).contains(&entry));
                    assert!((18.0..28.).contains(&peak) && held >= 60);
                    assert!(distance < 2.8 && slip.abs() < 1. && omega.y.abs() < 0.12);
                    assert!(errors[0][0] < 10. && errors[0][1] < 0.45);
                    assert!(errors[1][0] < 1. && errors[1][1] < 0.04);
                    assert!((entry..7.).contains(&v.length()));
                }
                forecast.issue(input);
            }
        }
    }
    Ok(())
}

#[derive(Clone, Copy, Debug)]
struct Trial {
    speed: f32,
    side: f32,
    steer: f32,
    pedal: f32,
    turn_ticks: usize,
    seed: Option<u32>,
    delay: usize,
    ballast: f32,
}

#[derive(Debug, PartialEq)]
enum Outcome {
    Recovered,
    Spin,
    Slow,
    Timeout,
}

#[derive(Default, Debug)]
struct Score {
    entry: f32,
    // Absent when the run ends before the first recovery command.
    release: Option<[f32; 3]>,
    peak_deg: f32,
    distance: f32,
    elapsed_ms: usize,
}

fn run_trial(t: Trial) -> CuResult<(Outcome, Score)> {
    let (mut app, id) = fixture();
    app.insert_resource(crate::grip::Grip(t.seed));
    app.world_mut()
        .get_mut::<avian3d::prelude::Mass>(id)
        .unwrap()
        .0 += t.ballast;
    if t.ballast != 0. {
        // Let the loaded suspension settle before stationary IMU calibration.
        super::advance(&mut app, 250);
    }
    let mut rig = PadImu::default();
    let mut queue = vec![Controls::default(); t.delay];
    let mut score = Score::default();
    let mut stable = 0;
    let turn = 510 + 500;
    let release = turn + t.turn_ticks;
    for step in 0..=release + 500 {
        app.insert_resource(queue[step % t.delay]);
        let sample = advance_pad(&mut app, id);
        let body = sample.q.inverse() * sample.v;
        let speed = body.x.hypot(body.z);
        let slip = (-body.x).atan2(-body.z).to_degrees();
        let rate = sample.omega.y;
        let nav = rig.step(&sample);
        if step < 510 {
            continue;
        }

        if step == turn {
            score.entry = speed;
        }
        if step >= turn {
            score.peak_deg = score.peak_deg.max(slip.abs());
        }
        if step == release {
            score.release = Some([speed, slip, rate]);
        }
        if step > release {
            score.distance += speed * 0.004;
            score.elapsed_ms += 4;
        }
        if step >= turn {
            if speed < 2. {
                return Ok((Outcome::Slow, score));
            }
            if slip.abs() >= 90. {
                return Ok((Outcome::Spin, score));
            }
        }
        if step > release {
            if slip.abs() < 1. && rate.abs() < 0.12 {
                stable += 1;
                if stable == 25 {
                    return Ok((Outcome::Recovered, score));
                }
            } else {
                stable = 0;
            }
        }
        let (steer, pedal) = if step < turn {
            (0., (0.05 + 0.8 * (t.speed - nav.forward)).clamp(0., 1.))
        } else if step < release {
            (t.side * t.steer, t.pedal)
        } else {
            recover(nav.slip())
        };
        queue[step % t.delay] = Controls { steer, pedal };
    }
    Ok((Outcome::Timeout, score))
}

const POWER_TURN: Trial = Trial {
    speed: 6.5,
    side: 1.,
    steer: 1.,
    pedal: 1.,
    turn_ticks: 150,
    seed: None,
    delay: 3,
    ballast: 0.,
};

#[test]
fn spin_and_recovery() -> CuResult<()> {
    for side in [-1., 1.] {
        let t = Trial { side, ..POWER_TURN };
        let (outcome, score) = run_trial(t)?;
        assert_eq!(outcome, Outcome::Recovered, "{score:?}");
        let [_, slip, rate] = score.release.unwrap();
        assert!(slip * side < -45. && rate * side > 0.);
        assert!(score.distance > 0. && score.distance < 6.);
        let (outcome, score) = run_trial(Trial {
            turn_ticks: 225,
            ..t
        })?;
        assert_eq!(outcome, Outcome::Spin, "{score:?}");
        assert!(score.peak_deg >= 90.);
    }
    Ok(())
}

fn report(t: Trial) -> CuResult<Outcome> {
    let (outcome, score) = run_trial(t)?;
    let seed = t.seed.map_or_else(|| "dry".to_owned(), |s| s.to_string());
    let release = match score.release {
        Some([v, slip, rate]) => format!("{v:.4},{slip:.4},{rate:.4}"),
        None => ",,".to_owned(),
    };
    eprintln!(
        "pad,{seed},{},{},{},{},{},{},{},{:.4},{release},{:.4},{:.4},{},{outcome:?}",
        t.delay * 4,
        t.ballast,
        t.speed,
        t.side * t.steer,
        t.pedal,
        t.turn_ticks * 4,
        if score.release.is_some() {
            "release"
        } else {
            "turn"
        },
        score.entry,
        score.peak_deg,
        score.distance,
        score.elapsed_ms
    );
    Ok(outcome)
}

#[test]
#[ignore = "offline skidpad sweep"]
fn spin_sweep() -> CuResult<()> {
    eprintln!(
        "pad,grip,delay_ms,ballast_kg,target_mps,steer,pedal,turn_ms,phase,entry_mps,release_mps,slip_deg,yaw_rad_s,peak_abs_deg,distance_m,elapsed_ms,outcome"
    );
    for side in [-1., 1.] {
        for speed in [6.5, 9., 12.] {
            for steer in [0.65, 1.] {
                for pedal in [-0.6, 0.25, 1.] {
                    if steer == 1. && pedal == 1. {
                        bracket(Trial {
                            speed,
                            side,
                            ..POWER_TURN
                        })?;
                        report(Trial {
                            speed,
                            side,
                            turn_ticks: 75,
                            ..POWER_TURN
                        })?;
                        continue;
                    }
                    for turn_ticks in [75, 150, 225] {
                        report(Trial {
                            speed,
                            side,
                            steer,
                            pedal,
                            turn_ticks,
                            ..POWER_TURN
                        })?;
                    }
                }
            }
        }
        // Change one condition at a time. Keep the final seed for validation.
        for (seed, delay, ballast) in [
            (Some(42), 3, 0.),
            (None, 6, 0.),
            (None, 3, 0.35),
            (Some(2026), 3, 0.),
        ] {
            bracket(Trial {
                side,
                seed,
                delay,
                ballast,
                ..POWER_TURN
            })?;
        }
    }
    Ok(())
}

// Find one adjacent pair of outcomes. Longer turns can also scrub
// speed, so do not assume the entire sweep is monotonic.
fn bracket(t: Trial) -> CuResult<()> {
    let (mut low, mut high) = (150, 225);
    assert_eq!(
        report(Trial {
            turn_ticks: low,
            ..t
        })?,
        Outcome::Recovered,
        "{t:?}"
    );
    assert_eq!(
        report(Trial {
            turn_ticks: high,
            ..t
        })?,
        Outcome::Spin,
        "{t:?}"
    );
    while high - low > 1 {
        let turn_ticks = (low + high) / 2;
        match report(Trial { turn_ticks, ..t })? {
            Outcome::Recovered => low = turn_ticks,
            Outcome::Spin => high = turn_ticks,
            Outcome::Slow | Outcome::Timeout => break,
        }
    }
    Ok(())
}
