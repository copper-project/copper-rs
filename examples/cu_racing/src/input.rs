//! Simulator driving controls, mode changes and resets.
use crate::car::{Car, Controls, START};
use crate::drivetrain::CenterDiff;
use crate::{grip, navigation, skidpad, track};
use avian3d::prelude::{AngularVelocity, LinearVelocity, Position, Rotation};
use bevy::prelude::*;

// Scale elapsed simulation time while keeping physics and sensors on 4 ms ticks.
pub(crate) fn fast_forward(keys: Res<ButtonInput<KeyCode>>, mut clock: ResMut<Time<Virtual>>) {
    let speed = if keys.pressed(KeyCode::KeyF) { 8. } else { 1. };
    if clock.relative_speed() != speed {
        clock.set_relative_speed(speed);
    }
}

// Full-scale travel times for keyboard input only. The motor and servo
// dynamics remain identical for direct commands in headless simulations.
const INPUT_RISE: f32 = 0.6;
const INPUT_RELEASE: f32 = 1.;
const INPUT_CUT: f32 = 0.08;

fn ramp_axis(current: f32, target: f32, dt: f32) -> f32 {
    if target == 0. {
        let step = dt / INPUT_RELEASE;
        return current - current.clamp(-step, step);
    }
    if current * target < 0. {
        // Spend the remaining tick on the opposite direction after crossing zero.
        let remaining = dt - current.abs() * INPUT_CUT;
        if remaining < 0. {
            return current + target * dt / INPUT_CUT;
        }
        return target * (remaining / INPUT_RISE).min(1.);
    }
    (current + target * dt / INPUT_RISE).clamp(-1., 1.)
}

// If the driver presses the opposing key before releasing the first,
// remember the newer direction until one of the keys is released.
fn key_axis(
    keys: &ButtonInput<KeyCode>,
    positive: KeyCode,
    negative: KeyCode,
    previous: f32,
) -> f32 {
    match (keys.pressed(positive), keys.pressed(negative)) {
        (false, false) => 0.,
        (true, false) => 1.,
        (false, true) => -1.,
        (true, true) if keys.just_pressed(negative) => -1.,
        (true, true) if keys.just_pressed(positive) => 1.,
        (true, true) => previous,
    }
}

// Bevy stores raw stick positions on Gamepad. Rescale each driving axis
// independently so moving the unused axis cannot change the command.
fn stick_axis(value: f32) -> f32 {
    const DEAD_ZONE: f32 = 0.07;
    value.signum() * (value.abs() - DEAD_ZONE).max(0.) / (1. - DEAD_ZONE)
}

pub(crate) fn manual_input(
    pilot: Option<NonSend<navigation::Pilot>>,
    pads: Query<&Gamepad>,
    windows: Query<&Window, With<bevy::window::PrimaryWindow>>,
    keys: Res<ButtonInput<KeyCode>>,
    time: Res<Time<Fixed>>,
    mut input: ResMut<Controls>,
    (mut using_pad, mut target): (Local<bool>, Local<Controls>),
) {
    if pilot.is_some_and(|p| !p.manual) {
        return;
    }
    if std::mem::take(&mut *using_pad) {
        // Never feed a previous stick position into the keyboard release ramp.
        *input = default();
    }
    if windows.iter().any(|window| !window.focused) {
        *input = default();
        *target = default();
        return;
    }
    for pad in &pads {
        // 80% cubic expo for fine corrections near center and full lock at the stops.
        let x = -stick_axis(pad.left_stick().x);
        let steer = x * (0.2 + 0.8 * x * x);
        let pedal = stick_axis(pad.right_stick().y);
        if steer != 0. || pedal != 0. {
            *using_pad = true;
            *input = Controls { steer, pedal };
            *target = default();
            return;
        }
    }
    target.steer = key_axis(&keys, KeyCode::Comma, KeyCode::Period, target.steer);
    target.pedal = key_axis(&keys, KeyCode::KeyA, KeyCode::KeyZ, target.pedal);
    input.steer = ramp_axis(input.steer, target.steer, time.delta_secs());
    input.pedal = ramp_axis(input.pedal, target.pedal, time.delta_secs());
}

pub(crate) type DrivingWindow<'w, 's> =
    Single<'w, 's, &'static Window, With<bevy::window::PrimaryWindow>>;

pub(crate) fn reset(
    (window, mut commands, mut pilot): (
        DrivingWindow,
        Commands,
        Option<NonSendMut<navigation::Pilot>>,
    ),
    mut on_pad: Local<bool>,
    mut grip: ResMut<grip::Grip>,
    (course, track): (Option<Res<track::Course>>, Option<Res<track::Track>>),
    keys: Res<ButtonInput<KeyCode>>,
    mut input: ResMut<Controls>,
    mut cars: Query<(
        &mut Car,
        &mut Transform,
        &mut Position,
        &mut Rotation,
        &mut LinearVelocity,
        &mut AngularVelocity,
    )>,
) {
    if !window.focused {
        *input = default();
    }
    let new_seed = keys.just_pressed(KeyCode::KeyG);
    if new_seed {
        grip.0 = Some(grip.0.map_or(0, |seed| seed.wrapping_add(1)));
    }
    let switch = keys.just_pressed(KeyCode::KeyP);
    let rejoin = keys.just_pressed(KeyCode::Backspace);
    let toggle = keys.just_pressed(KeyCode::Tab) && !switch && !rejoin;
    let start_auto = toggle && pilot.is_none();
    if start_auto {
        *on_pad = false;
    } else if switch {
        *on_pad = !*on_pad;
    }
    let mut automatic = start_auto || pilot.as_ref().is_some_and(|p| !p.manual);
    if switch || rejoin {
        automatic = false;
    } else if toggle && let Some(pilot) = pilot.as_mut() {
        *input = default();
        if pilot.sensors.as_ref().is_some_and(|s| s.has_track()) {
            pilot.manual = !pilot.manual;
            automatic = !pilot.manual;
        } else {
            automatic = false;
            commands.queue(|world: &mut World| {
                world.remove_non_send::<navigation::Pilot>();
            });
        }
    }
    let start = if *on_pad {
        START + track::PAD
    } else {
        track.as_deref().copied().unwrap_or_default().start()
    };
    for (mut car, mut pose, mut position, mut rotation, mut v, mut omega) in &mut cars {
        if new_seed {
            for wheel in &mut car.wheels {
                wheel.grip_loss = 0.;
            }
        }
        if keys.just_pressed(KeyCode::KeyD) {
            car.motor.setting = match car.motor.setting {
                CenterDiff::Soft => CenterDiff::Stiff,
                CenterDiff::Stiff => CenterDiff::Soft,
            };
        }
        let restart = start_auto || switch || keys.just_pressed(KeyCode::KeyR);
        if restart || rejoin || position.y < -2.5 {
            *input = default();
            if *on_pad {
                commands.queue(skidpad::start);
            } else {
                commands.queue(|world: &mut World| {
                    world.remove_non_send::<skidpad::Run>();
                });
            }
            if automatic {
                commands.queue(|world: &mut World| {
                    world.insert_non_send(navigation::Pilot::default());
                });
            } else if pilot.is_some() {
                commands.queue(|world: &mut World| {
                    world.remove_non_send::<navigation::Pilot>();
                });
            }
            let setting = car.motor.setting;
            *car = default();
            car.motor.setting = setting;
            *pose = match &course {
                Some(course) if !restart && !*on_pad => course.recovery(position.0),
                _ => Transform::from_translation(start),
            };
            position.0 = pose.translation;
            rotation.0 = pose.rotation;
            v.0 = Vec3::ZERO;
            omega.0 = Vec3::ZERO;
        }
    }
}

#[test]
fn pulses_hold_partial_input_and_cross_neutral_quickly() {
    for sign in [-1., 1.] {
        let mut pedal = 0.;
        for _ in 0..100 {
            pedal = ramp_axis(pedal, sign, 0.004);
        }
        let start = pedal;
        // 60 ms held and 100 ms released should maintain a partial request.
        for _ in 0..10 {
            for _ in 0..15 {
                pedal = ramp_axis(pedal, sign, 0.004);
            }
            for _ in 0..25 {
                pedal = ramp_axis(pedal, 0., 0.004);
            }
        }
        assert!((pedal - start).abs() < 0.001);
        for _ in 0..100 {
            pedal = ramp_axis(pedal, sign, 0.004);
        }
        assert_eq!(pedal, sign);
        for _ in 0..20 {
            pedal = ramp_axis(pedal, -sign, 0.004);
        }
        assert!(pedal.abs() < 0.001);
        for _ in 0..50 {
            pedal = ramp_axis(pedal, -sign, 0.004);
        }
        assert!((pedal + sign / 3.).abs() < 0.001);
        for _ in 0..100 {
            pedal = ramp_axis(pedal, 0., 0.004);
        }
        assert_eq!(pedal, 0.);
    }
}
