//! Isolated skidpad experiment. Only the scorer can see chassis motion.
use super::{Controls, fixture};
use crate::control::skidpad::DT;
use avian3d::prelude::{AngularVelocity, LinearVelocity, Rotation};
use bevy::prelude::{App, Entity, Quat, Vec3};

struct Motion {
    forward: f32,
    slip: f32,
}

struct Sample {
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
}
impl PadImu {
    fn step(&mut self, s: &Sample) -> Motion {
        let quantize = |v: Vec3| (v * 1000.).round() / 1000.;
        let gyro = quantize(s.q.inverse() * s.omega);
        let force = quantize(crate::sensors::specific_force(s.q, s.v, self.prev));
        self.prev = s.v;
        self.rotation = (self.rotation * Quat::from_scaled_axis(gyro * DT)).normalize();
        self.velocity += (self.rotation * force - Vec3::Y * 9.80665) * DT;
        let body = self.rotation.inverse() * self.velocity;
        Motion {
            forward: -body.z,
            slip: (-body.x).atan2((-body.z).max(0.5)),
        }
    }
}

fn advance_pad(app: &mut App, id: Entity) -> Sample {
    app.update();
    let car = app.world().entity(id);
    Sample {
        q: car.get::<Rotation>().unwrap().0,
        v: car.get::<LinearVelocity>().unwrap().0,
        omega: car.get::<AngularVelocity>().unwrap().0,
    }
}

fn recover(slip: f32) -> (f32, f32) {
    ((slip * 1.4).clamp(-0.5, 0.5), 0.2)
}

fn request(tick: usize, side: f32, nav: &Motion) -> Controls {
    let speed = nav.forward;

    let slip = nav.slip * side;
    let (steer, pedal) = match tick {
        0..500 => (0., (0.05 + 0.8 * (6.5 - speed)).clamp(0., 0.5)),
        500..575 => (0.85, 0.25),
        575..640 => ((0.25 + 3. * (slip + 0.2)).clamp(-0.5, 0.8), 0.4),
        _ => recover(slip),
    };
    Controls {
        steer: steer * side,
        pedal,
    }
}

#[test]
fn controlled_slide() {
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
            for step in 0..=1250 {
                app.insert_resource(queue[step % 3]);
                let sample = advance_pad(&mut app, id);
                assert!(
                    app.world()
                        .get::<crate::car::Car>(id)
                        .unwrap()
                        .wheels
                        .iter()
                        .all(|wheel| wheel.grip_loss == 0.)
                );
                let Sample { q, v, omega } = sample;
                let nav = rig.step(&sample);
                if step < 510 {
                    continue;
                }

                let tick = step - 510;
                queue[step % 3] = request(tick, side, &nav);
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
                    distance += v.length() * DT;
                }
                if tick == 740 {
                    assert!((6.4..6.6).contains(&entry));
                    assert!((18.0..28.).contains(&peak) && held >= 60);
                    assert!(distance < 2.8 && slip.abs() < 1. && omega.y.abs() < 0.12);
                    assert!((entry..7.).contains(&v.length()));
                }
            }
        }
    }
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
    // Absent when the run ends before the first recovery command.
    release: Option<[f32; 3]>,
    peak_deg: f32,
    distance: f32,
}

fn power_turn(side: f32, turn_ticks: usize) -> (Outcome, Score) {
    let (mut app, id) = fixture();
    let mut rig = PadImu::default();
    let mut queue = [Controls::default(); 3];
    let mut score = Score::default();
    let mut stable = 0;
    let turn = 510 + 500;
    let release = turn + turn_ticks;
    for step in 0..=release + 500 {
        app.insert_resource(queue[step % 3]);
        let sample = advance_pad(&mut app, id);
        let body = sample.q.inverse() * sample.v;
        let speed = body.x.hypot(body.z);
        let slip = (-body.x).atan2(-body.z).to_degrees();
        let rate = sample.omega.y;
        let nav = rig.step(&sample);
        if step < 510 {
            continue;
        }

        if step >= turn {
            score.peak_deg = score.peak_deg.max(slip.abs());
        }
        if step == release {
            score.release = Some([speed, slip, rate]);
        }
        if step > release {
            score.distance += speed * DT;
        }
        if step >= turn {
            if speed < 2. {
                return (Outcome::Slow, score);
            }
            if slip.abs() >= 90. {
                return (Outcome::Spin, score);
            }
        }
        if step > release {
            if slip.abs() < 1. && rate.abs() < 0.12 {
                stable += 1;
                if stable == 25 {
                    return (Outcome::Recovered, score);
                }
            } else {
                stable = 0;
            }
        }
        let (steer, pedal) = if step < turn {
            (0., (0.05 + 0.8 * (6.5 - nav.forward)).clamp(0., 1.))
        } else if step < release {
            (side, 1.)
        } else {
            recover(nav.slip)
        };
        queue[step % 3] = Controls { steer, pedal };
    }
    (Outcome::Timeout, score)
}

#[test]
fn spin_and_recovery() {
    for side in [-1., 1.] {
        let (outcome, score) = power_turn(side, 150);
        assert_eq!(outcome, Outcome::Recovered, "{score:?}");
        let [_, slip, rate] = score.release.unwrap();
        assert!(slip * side < -45. && rate * side > 0.);
        assert!(score.distance > 0. && score.distance < 6.);
        let (outcome, score) = power_turn(side, 225);
        assert_eq!(outcome, Outcome::Spin, "{score:?}");
        assert!(score.peak_deg >= 90.);
    }
}
