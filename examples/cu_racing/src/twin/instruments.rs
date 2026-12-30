//! Reconstructed commands and estimates from the Twin's own sensor stream.
mod diagram;
use super::{LAVENDER, REFERENCE, Receiver};
use crate::{
    car::{self, Controls},
    control::actuation::ERPM_PER_MPS,
    drivetrain::{Drivetrain, NO_LOAD_SPEED},
};
use bevy::prelude::*;
use diagram::MovingPart;

pub(super) const WIDTH: f32 = 300.;
const BAR: f32 = WIDTH - 48.;
const RACK: f32 = 148.;
const NEUTRAL: f32 = 174.;
const TRAVEL: f32 = 39.;
const GREEN: Color = Color::srgb_u8(166, 227, 161);
const RED: Color = Color::srgb_u8(243, 100, 119);
const MUTED: Color = Color::srgb_u8(166, 173, 200);
const TRACK: Color = Color::srgb_u8(49, 50, 68);

#[derive(Default)]
pub(super) struct Instruments {
    pending: [Controls; 3],
    motor: Drivetrain,
    aero: car::Aerodynamics,
    steering: f32,
    feedback: Option<cu_vesc::Feedback>,
}

impl Instruments {
    pub(super) fn sample(
        &mut self,
        command: Option<Controls>,
        feedback: Option<cu_vesc::Feedback>,
    ) {
        // Two queued ticks plus one actuation tick before the IMU observes the response.
        self.feedback = feedback.filter(|f| f.fault == 0);
        let [applied, next, last] = self.pending;
        self.pending = [next, last, command.unwrap_or_default()];
        let dt = 1. / car::HZ as f32;
        self.steering = car::servo(self.steering, applied.steer, dt);
        if let Some(f) = self.feedback {
            // Anchor the motor model to the encoder each tick. External wheel
            // torques are already reflected in the measured shaft speed.
            self.motor.speed = f.erpm as f32 / ERPM_PER_MPS;
            self.motor.step([0.; 4], applied.pedal.clamp(-1., 1.), dt);
        }
    }
}

// Quasi-static force and moment balance in body axes. The Twin has no
// suspension travel or body selector, so it uses the nominal shell model.
fn loads(aero: &car::Aerodynamics, velocity: Vec3, accel_g: [f32; 3]) -> (f32, [f32; 4]) {
    use car::{HALF_TRACK, HEIGHT, LF, LR, MASS};
    let (drag, lift) = aero.forces(velocity, Vec3::NEG_Z, Vec3::Y);
    let [forward, left, up] = accel_g.map(|g| g * 9.80665 * MASS);
    let total = (up - drag.y - lift.y).max(0.);
    let thrust = forward + drag.z + lift.z;
    let front =
        ((LR * total - HEIGHT * thrust + aero.center_z * lift.y) / (LF + LR)).clamp(0., total);
    let rear = total - front;
    // Equal front/rear roll stiffness. A lifted tire cannot carry tension.
    let transfer = (left + drag.x + lift.x) * HEIGHT / (4. * HALF_TRACK);
    let split = |axle: f32| {
        let l = (axle * 0.5 - transfer).clamp(0., axle);
        [l, axle - l]
    };
    let [fl, fr] = split(front);
    let [rl, rr] = split(rear);
    (lift.y.abs(), [fl, fr, rl, rr])
}

struct Tires {
    lateral: [f32; 4],
    overspin: f32,
}

fn tire_estimates(velocity: Vec3, omega: Vec3, steering: f32, shaft: f32) -> Tires {
    let mut rolling = 0.;
    let lateral = std::array::from_fn(|i| {
        let mount = car::mount(i);
        let angle = car::wheel_angle(i < 2, mount, steering, &car::Alignment::default());
        let local =
            Quat::from_rotation_y(-angle) * (velocity + omega.cross(mount - Vec3::Y * car::HEIGHT));
        rolling -= local.z * 0.25;
        (local.x / local.z.abs().max(1.)).atan().to_degrees()
    });
    // A single motor encoder observes only the mean of the four tread speeds.
    Tires {
        lateral,
        overspin: (shaft - rolling) / rolling.abs().max(1.),
    }
}

#[derive(Component)]
pub(super) enum Reading {
    Speed,
    Rack,
    Road,
    Pedal,
    Slip(usize),
    Load(usize),
    Spin,
    Downforce,
    Motor,
    Attitude,
}
#[derive(Component)]
pub(super) enum Gauge {
    Speed,
    Rack,
    Power,
    Brake,
}

impl Gauge {
    fn set(&self, bar: &mut Node, speed: f32, steer: f32, pedal: f32) {
        match self {
            Gauge::Speed => bar.width = px(BAR * (speed / NO_LOAD_SPEED).min(1.)),
            Gauge::Rack => {
                bar.left = px(24. + (1. - steer.max(0.)) * RACK / 2.);
                bar.width = px(steer.abs() * RACK / 2.);
            }
            Gauge::Power => {
                let height = pedal.max(0.) * TRAVEL;
                bar.top = px(NEUTRAL - height);
                bar.height = px(height);
            }
            Gauge::Brake => bar.height = px((-pedal).max(0.) * TRAVEL),
        }
    }
}

fn rect(x: f32, y: f32, w: f32, h: f32) -> Node {
    Node {
        position_type: PositionType::Absolute,
        left: px(x),
        top: px(y),
        width: px(w),
        height: px(h),
        ..default()
    }
}

pub(super) fn setup(commands: &mut Commands, camera: Entity, font: Handle<Font>) {
    commands
        .spawn((
            UiTargetCamera(camera),
            Node {
                position_type: PositionType::Absolute,
                right: px(0),
                top: px(0),
                bottom: px(0),
                width: px(WIDTH),
                border: UiRect::left(px(1)),
                ..default()
            },
            BackgroundColor(Color::BLACK),
            BorderColor::all(TRACK),
        ))
        .with_children(|panel| {
            let label = |x, y, size, text: &str, color| {
                (
                    Text::new(text.to_owned()),
                    TextFont {
                        font: font.clone().into(),
                        font_size: FontSize::Px(size),
                        ..default()
                    },
                    TextColor(color),
                    Node {
                        position_type: PositionType::Absolute,
                        left: px(x),
                        top: px(y),
                        ..default()
                    },
                )
            };
            panel.spawn(label(24., 12., 13., "SPEED", MUTED));
            panel.spawn((Reading::Road, label(182., 44., 15., "--", MUTED)));
            panel.spawn((Reading::Speed, label(24., 33., 26., "--", REFERENCE)));
            panel.spawn((rect(24., 74., BAR, 10.), BackgroundColor(TRACK)));
            panel.spawn((
                Gauge::Speed,
                rect(24., 74., 0., 10.),
                BackgroundColor(REFERENCE),
            ));
            for i in 0..=24 {
                let x = 24. + BAR * i as f32 / 24.;
                let major = i % 4 == 0;
                panel.spawn((
                    rect(x, 87., 1., if major { 9. } else { 4. }),
                    BackgroundColor(MUTED),
                ));
                if major {
                    let mark = format!("{:.0}", NO_LOAD_SPEED * i as f32 / 24.);
                    panel.spawn(label(x - mark.len() as f32 * 3.5, 99., 12., &mark, MUTED));
                }
            }
            panel.spawn(label(24., 135., 13., "AUTO RACK", MUTED));
            panel.spawn((Reading::Rack, label(24., 155., 17., "--", LAVENDER)));
            panel.spawn((rect(24., 184., RACK, 6.), BackgroundColor(TRACK)));
            panel.spawn((
                Gauge::Rack,
                rect(24., 184., 0., 6.),
                BackgroundColor(LAVENDER),
            ));
            for (x, name) in [(24., "L"), (24. + RACK / 2., "0"), (24. + RACK, "R")] {
                panel.spawn((rect(x, 180., 1., 14.), BackgroundColor(MUTED)));
                panel.spawn(label(x - 4., 198., 12., name, MUTED));
            }
            panel.spawn((
                rect(202., NEUTRAL - TRAVEL, 16., TRAVEL * 2.),
                BackgroundColor(TRACK),
            ));
            panel.spawn((
                Gauge::Power,
                rect(202., NEUTRAL, 16., 0.),
                BackgroundColor(GREEN),
            ));
            panel.spawn((
                Gauge::Brake,
                rect(202., NEUTRAL, 16., 0.),
                BackgroundColor(RED),
            ));
            panel.spawn((
                rect(197., NEUTRAL - 1., 26., 2.),
                BackgroundColor(Color::WHITE),
            ));
            panel.spawn((
                Reading::Pedal,
                label(226., NEUTRAL - 11., 16., "--", Color::WHITE),
            ));
            diagram::plan(panel);
            panel.spawn(label(24., 237., 13., "WHEEL LOAD", REFERENCE));
            panel.spawn(label(191., 237., 13., "SLIP ANGLE", LAVENDER));
            for i in 0..4 {
                let x = if i % 2 == 0 { 17. } else { 218. };
                let y = if i < 2 { 303. } else { 419. };
                panel.spawn((Reading::Load(i), label(x, y - 20., 14., "--", REFERENCE)));
                panel.spawn((Reading::Slip(i), label(x, y + 2., 14., "--", LAVENDER)));
            }
            panel.spawn(label(24., 472., 13., "OVERSPIN", MUTED));
            panel.spawn((Reading::Spin, label(207., 470., 16., "--", Color::WHITE)));
            diagram::profile(panel);
            panel.spawn(label(24., 517., 13., "DOWNFORCE", REFERENCE));
            panel.spawn((Reading::Downforce, label(24., 537., 16., "--", REFERENCE)));
            panel.spawn(label(200., 517., 13., "SHELL", MUTED));
            panel.spawn(label(200., 537., 13., "ESTIMATE", MUTED));
            panel.spawn(label(24., 648., 12., "PITCH     ROLL      SIDESLIP", MUTED));
            panel.spawn((Reading::Attitude, label(24., 665., 14., "--", Color::WHITE)));
            panel.spawn((Reading::Motor, label(24., 695., 14., "--", REFERENCE)));
            for y in [124., 225., 501.] {
                panel.spawn((rect(24., y, BAR, 1.), BackgroundColor(TRACK)));
            }
        });
}

pub(super) fn update(
    receiver: NonSend<Receiver>,
    mut labels: Query<(&Reading, &mut Text, &mut TextColor)>,
    mut bars: Query<(&Gauge, &mut Node)>,
    mut parts: Query<(&MovingPart, &mut UiTransform, Option<&mut BackgroundColor>)>,
) {
    let data = receiver.link.as_ref().and_then(|_| {
        Some((
            receiver.mission()?,
            receiver.command?,
            receiver.instruments.feedback?,
        ))
    });
    let (speed, steer, pedal) = data.as_ref().map_or((0., 0., 0.), |(m, c, _)| {
        (
            m.velocity.length(),
            c.steer.clamp(-1., 1.),
            c.pedal.clamp(-1., 1.),
        )
    });
    for (g, mut bar) in &mut bars {
        g.set(&mut bar, speed, steer, pedal);
    }
    let Some((m, _, feedback)) = data else {
        for (part, mut transform, color) in &mut parts {
            *transform = UiTransform::IDENTITY;
            if let MovingPart::Wheel(_) = part
                && let Some(mut color) = color
            {
                color.0 = TRACK;
            }
        }
        for (_, mut label, _) in &mut labels {
            label.0 = "--".into();
        }
        return;
    };
    let velocity = m.rotation.inverse() * m.velocity;
    let [x, y, z] = feedback.gyro_dps.map(f32::to_radians);
    let tires = tire_estimates(
        velocity,
        Vec3::new(-y, z, -x),
        receiver.instruments.steering,
        feedback.erpm as f32 / ERPM_PER_MPS,
    );
    let (downforce, wheel_load) = loads(&receiver.instruments.aero, velocity, feedback.accel_g);
    let (_, pitch, roll) = m.rotation.to_euler(EulerRot::YXZ);
    let beta = if velocity.xz().length() > 0.1 {
        velocity.x.atan2(-velocity.z).to_degrees()
    } else {
        0.
    };
    for (part, mut transform, color) in &mut parts {
        match *part {
            MovingPart::Wheel(i) => {
                let angle = car::wheel_angle(
                    i < 2,
                    car::mount(i),
                    receiver.instruments.steering,
                    &car::Alignment::default(),
                );
                transform.rotation = Rot2::radians(-angle);
                if let Some(mut color) = color {
                    color.0 = TRACK.mix(&REFERENCE, (wheel_load[i] / 18.).clamp(0., 1.));
                }
            }
            MovingPart::Profile => transform.rotation = Rot2::radians(pitch.clamp(-0.12, 0.12)),
            MovingPart::Arrow => {
                let length = 0.48 + 0.52 * (downforce / 1.5).clamp(0., 1.);
                transform.scale.y = length;
                transform.translation = Val2::px(0., 20. * (1. - length));
            }
        }
    }
    for (reading, mut label, mut color) in &mut labels {
        label.0 = match *reading {
            Reading::Speed => format!("{speed:.1} m/s"),
            Reading::Road => format!("{:3.0} km/h", speed * 3.6),
            Reading::Rack => format!(
                "{:+.1}° {:+4.0}%",
                (steer * crate::car::STEERING_LOCK.raw()).to_degrees(),
                steer * 100.
            ),
            Reading::Pedal => {
                color.0 = if pedal > 0. {
                    GREEN
                } else if pedal < 0. {
                    RED
                } else {
                    Color::WHITE
                };
                format!("{:3.0}%", pedal.abs() * 100.)
            }
            Reading::Load(i) => format!("{:4.1} N", wheel_load[i]),
            Reading::Slip(i) => format!("{:+5.1}°", tires.lateral[i]),
            Reading::Spin => format!("{:+6.1}%", tires.overspin * 100.),
            Reading::Downforce => format!("{downforce:.2} N"),
            Reading::Motor => format!(
                "MOTOR  {:5.0} rpm   {:+6.1} A",
                feedback.erpm as f32 / 2.,
                receiver.instruments.motor.current
            ),
            Reading::Attitude => format!(
                "{:+5.1}°   {:+5.1}°   {beta:+5.1}°",
                pitch.to_degrees(),
                roll.to_degrees()
            ),
        };
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn slip_uses_body_motion_and_mean_encoder_speed() {
        let straight = tire_estimates(Vec3::NEG_Z * 10., Vec3::ZERO, 0., 11.);
        assert_eq!(straight.lateral[0], 0.);
        assert!(straight.lateral[2] < 0. && straight.lateral[3] > 0.);
        assert!((straight.overspin - 0.1).abs() < 0.001);
        let sliding = tire_estimates(Vec3::new(1., 0., -10.), Vec3::ZERO, 0., 8.);
        assert!((sliding.lateral[0] - 5.71).abs() < 0.01);
        assert!((sliding.overspin + 0.2).abs() < 0.001);
        let stopped = tire_estimates(Vec3::ZERO, Vec3::ZERO, 0., 0.);
        assert_eq!(stopped.overspin, 0.);
        assert_eq!(stopped.lateral, [0.; 4]);
    }

    #[test]
    fn pedal_bars_grow_from_neutral_and_clear_on_reversal() {
        let mut power = rect(24., NEUTRAL, 24., 0.);
        let mut brake = power.clone();
        for (pedal, up, down) in [(1., TRAVEL, 0.), (-1., 0., TRAVEL), (0., 0., 0.)] {
            Gauge::Power.set(&mut power, 0., 0., pedal);
            Gauge::Brake.set(&mut brake, 0., 0., pedal);
            assert_eq!((power.top, power.height), (px(NEUTRAL - up), px(up)));
            assert_eq!((brake.top, brake.height), (px(NEUTRAL), px(down)));
        }
    }

    #[test]
    fn load_balance_transfers_weight_and_conserves_total() {
        let aero = car::Aerodynamics::default();
        let (df, [fl, fr, rl, rr]) = loads(&aero, Vec3::ZERO, [0., 0., 1.]);
        assert_eq!(df, 0.);
        assert_eq!(fl, fr);
        assert_eq!(rl, rr);
        let (df, [a, b, c, d]) = loads(&aero, Vec3::NEG_Z * 10., [0.4, 0.25, 1.]);
        assert!(df > 0. && a + b < fl + fr && b > a && d > c);
        assert!((a + b + c + d - df - car::MASS * 9.80665).abs() < 0.001);
        assert_eq!(loads(&aero, Vec3::ZERO, [0.; 3]).1, [0.; 4]);
    }

    #[test]
    fn rack_estimate_waits_for_actuation() {
        let mut panel = Instruments::default();
        for _ in 0..3 {
            panel.sample(
                Some(Controls {
                    steer: 1.,
                    pedal: 0.5,
                }),
                Some(default()),
            );
            assert_eq!(panel.steering, 0.);
        }
        assert_eq!(panel.motor.current, 0.);
        panel.sample(Some(default()), Some(default()));
        assert!(panel.motor.current > 0.);
        panel.sample(None, None);
        assert!(panel.steering > 0.);
        assert!(panel.feedback.is_none());
    }
}
