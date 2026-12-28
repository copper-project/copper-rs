//! Isolated skidpad experiment. Only the scorer can see chassis motion.
use super::{Controls, fixture};
use crate::navigation::{Rig, Sample};
use avian3d::prelude::{AngularVelocity, LinearVelocity, Position, Rotation};
use bevy::prelude::Vec3;
use cu_racing_driver::{predictor::Forecast, track::Drive};
use cu29::prelude::*;
use cu29::units::si::{angle::radian, f32::Angle, velocity::meter_per_second};

fn request(tick: usize, side: f32, nav: &cu_gnss_imu::Navigation) -> Drive {
    let speed = nav.forward.get::<meter_per_second>();
    assert!(tick < 500 || nav.sideslip_valid);
    let slip = nav.sideslip.get::<radian>() * side;
    let (steer, pedal) = match tick {
        0..500 => (0., (0.05 + 0.8 * (6.5 - speed)).clamp(0., 0.5)),
        500..575 => (0.85, 0.25),
        575..640 => ((0.25 + 3. * (slip + 0.2)).clamp(-0.5, 0.8), 0.4),
        _ => ((slip * 1.4).clamp(-0.5, 0.5), 0.2),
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
            let mut rig = Rig::new(Vec3::ZERO)?;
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
                app.update();
                let car = app.world().entity(id);
                let p = car.get::<Position>().unwrap().0;
                let q = car.get::<Rotation>().unwrap().0;
                let v = car.get::<LinearVelocity>().unwrap().0;
                let omega = car.get::<AngularVelocity>().unwrap().0;
                let response = rig.step(Sample {
                    p,
                    q,
                    v,
                    omega,
                    dropout: false,
                })?;
                if step < 510 {
                    continue;
                }
                let nav = response.observed.unwrap();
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
                    yaw = Some(nav.yaw.get::<radian>());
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
