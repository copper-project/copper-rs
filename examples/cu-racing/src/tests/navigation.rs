use super::{Controls, fixture};
use crate::navigation::{Response, Rig, Sample};
use avian3d::prelude::{AngularVelocity, LinearVelocity, Position, Rotation};
use bevy::prelude::Vec3;
use cu29::prelude::*;
use cu29::units::si::{angle::radian, length::meter, velocity::meter_per_second};

#[test]
fn estimate_slide_from_delayed_rtk_and_imu() -> CuResult<()> {
    run(Scenario::Slide)
}

#[test]
fn autonomous_lap() -> CuResult<()> {
    run(Scenario::Lap)
}

#[test]
fn brake_on_rtk_dropout() -> CuResult<()> {
    run(Scenario::Dropout)
}

#[derive(PartialEq)]
enum Scenario {
    Slide,
    Lap,
    Dropout,
}

fn run(scenario: Scenario) -> CuResult<()> {
    let lap = scenario != Scenario::Slide;
    let dropout = scenario == Scenario::Dropout;
    let (mut world, id) = if lap {
        super::build_fixture(Some(crate::track::spawn))
    } else {
        fixture()
    };
    let mut queue = [Controls::default(); 3];
    let mut gate = 1;
    let mut last_position = Vec3::ZERO;
    let mut max_error = 0f32;
    let mut rig = Rig::new(world.world().get::<LinearVelocity>(id).unwrap().0)?;
    let mut peak = 0f32;
    for step in 0usize..500 + if lap { 21250 } else { 1450 } {
        let tick = step.saturating_sub(500);
        if lap || step <= 500 {
            world.insert_resource(queue[tick % 3]);
        } else {
            world.insert_resource(if tick < 200 {
                Controls {
                    steer: 0.25,
                    pedal: 0.4,
                }
            } else if tick < 700 {
                Controls {
                    steer: 0.25,
                    pedal: 0.06,
                }
            } else {
                Controls {
                    steer: 0.75,
                    pedal: 1.,
                }
            });
        }
        world.update();

        let car = world.world().entity(id);
        let p = car.get::<Position>().unwrap().0;
        let q = car.get::<Rotation>().unwrap().0;
        let v = car.get::<LinearVelocity>().unwrap().0;
        let omega = car.get::<AngularVelocity>().unwrap().0;
        let Response { command, observed } = rig.step(Sample {
            p,
            q,
            v,
            omega,
            dropout: dropout && (500..600).contains(&tick),
        })?;
        if step < 510 {
            assert!(observed.is_none());
            continue;
        }

        if lap {
            let c =
                command.unwrap_or_else(|| panic!("no drive at {tick}, gate {gate}, {observed:?}"));
            if dropout {
                if tick == 500 {
                    assert!(v.length() > 4.);
                }
                // Last fix was sampled at tick 475. Exceed 180 ms at tick 521.
                if tick >= 521 {
                    assert_eq!(c.pedal, -0.5);
                }
                if tick == 560 {
                    assert!(observed.is_none());
                }
                if tick == 1000 {
                    assert!(observed.is_some());
                    assert!(v.length() < 0.1, "speed after braking {}", v.length());
                    break;
                }
            } else {
                assert!(observed.is_some(), "lost localization at {tick}");
            }
            queue[tick % 3] = Controls {
                steer: c.angle.get::<radian>() / 0.4189,
                pedal: c.pedal,
            };
            // Score each oriented cross-section in order using only the external road.
            let road = &world.world().resource::<crate::laguna::Course>().road;
            let section = road[gate % road.len()];
            let forward = Vec3::Y.cross(section.right);
            let offset = p - section.center;
            let error = offset.dot(section.right).abs();
            max_error = max_error.max(error);
            assert!(
                error + 0.35 < crate::track::HALF_WIDTH,
                "exit at {tick}, gate {gate}, error {error}"
            );
            if offset.dot(forward) >= 0. && (last_position - section.center).dot(forward) < 0. {
                gate += 1;
                if gate > road.len() {
                    assert!(max_error < 0.2, "peak error {max_error} at tick {tick}");
                    break;
                }
            }
            last_position = p;
            continue;
        }
        let n = observed.unwrap();
        assert_eq!(
            n.fix_age,
            CuDuration::from_millis(40 + (tick as u64 - 10) % 25 * 4)
        );
        let err = (n.east.get::<meter>() + p.z).hypot(n.north.get::<meter>() + p.x);
        assert!(err < 0.08, "position error {err} at {tick}");
        let body = q.inverse() * v;
        let nose = q * Vec3::NEG_Z;
        let yaw_error = n.yaw.get::<radian>() - (-nose.x).atan2(-nose.z);
        assert!(
            yaw_error.cos() > 0.06f32.cos(),
            "yaw error {yaw_error} at {tick}"
        );
        let velocity_error = (n.forward.get::<meter_per_second>() + body.z)
            .hypot(n.left.get::<meter_per_second>() + body.x);
        assert!(
            velocity_error < 0.25,
            "velocity error {velocity_error} at {tick}"
        );
        if v.length() > 2. {
            let beta = (-body.x).atan2(-body.z);
            peak = peak.max(beta.abs());
            assert!(
                n.sideslip_valid && (n.sideslip.get::<radian>() - beta).abs() < 0.06,
                "slip at {tick}"
            );
        }
    }
    if scenario == Scenario::Lap {
        assert!(
            gate > crate::laguna::COUNT,
            "timeout gate {gate}, peak error {max_error}"
        );
    } else if scenario == Scenario::Slide {
        assert!(peak > 0.7, "exercise a real slide, peak {peak}");
    }

    Ok(())
}
