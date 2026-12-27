//! Quantized receiver and IMU adapters outside the navigation graph.
use super::{Controls, fixture};
use avian3d::prelude::{AngularVelocity, LinearVelocity, Position, Rotation};
use bevy::prelude::Vec3;
use cu_gnss_payloads::*;
use cu_sensor_payloads::ImuPayload;
use cu29::prelude::*;
use cu29::units::si::{
    angle::radian,
    f32::{Length, Velocity},
    length::meter,
    velocity::meter_per_second,
};

#[expect(
    dead_code,
    reason = "Types checked by generated Copper endpoint bindings"
)]
type Imu = cu29::simulation::CuSimSrcTask<ImuPayload>;
#[expect(
    dead_code,
    reason = "Types checked by generated Copper endpoint bindings"
)]
type Gnss = cu29::simulation::CuSimSrcTaskPack<
    output_msg!(
        GnssEpochTime,
        GnssFixSolution,
        GnssAccuracy,
        GnssSatsInView,
        GnssSatelliteState,
        GnssSignalState,
        GnssRfStatus,
        GnssInfoText,
        GnssCommandAck,
        GnssRawUbxFrame
    ),
>;
#[expect(
    dead_code,
    reason = "Types checked by generated Copper endpoint bindings"
)]
type EstimateSink = cu29::simulation::CuSimSinkTask<(cu_gnss_imu::Navigation,)>;

#[expect(dead_code, reason = "Generated actuator binding")]
type Actuators = cu29::simulation::CuSimSinkTask<(cu_racing_driver::track::Drive,)>;

#[copper_runtime(config = "navigation.ron", sim_mode = true)]
struct NavigationApp {}

fn sensor_axes(v: Vec3) -> [f32; 3] {
    [-v.z, -v.x, v.y].map(|x| (x * 1000.).round() / 1000.)
}

fn receiver(p: Vec3, v: Vec3) -> GnssFixSolution {
    let quantize = |x: f64| (x * 1e7).round() / 1e7;
    let [east, north, up] = sensor_axes(v);
    GnssFixSolution {
        fix_type: GnssFixType::Fix3D,
        gnss_fix_ok: true,
        differential_solution: true,
        carrier_solution: 2,
        invalid_llh: false,
        position: GeodeticPosition::from_degrees(
            quantize(35. - p.x as f64 / 110940.),
            quantize(-120. - p.z as f64 / 91289.),
        ),
        height_ellipsoid: Length::new::<meter>(50. + (p.y * 1000.).round() / 1000.),
        velocity_east: Velocity::new::<meter_per_second>(east),
        velocity_north: Velocity::new::<meter_per_second>(north),
        velocity_down: Velocity::new::<meter_per_second>(-up),
        ..Default::default()
    }
}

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
    let (clock, mock) = RobotClock::mock();
    let mut lifecycle = |_: default::SimStep| SimOverride::ExecuteByRuntime;
    let app = NavigationApp::builder()
        .with_clock(clock.clone())
        .with_sim_callback(&mut lifecycle)
        .build()?;
    let mut running = app.start(&mut lifecycle)?;
    let (mut world, id) = if lap {
        super::build_fixture(Some(crate::track::spawn))
    } else {
        fixture()
    };
    let mut queue = [Controls::default(); 3];
    let mut gate = 1;
    let mut last_position = Vec3::ZERO;
    let mut max_error = 0f32;
    let mut previous = world.world().get::<LinearVelocity>(id).unwrap().0;
    let mut pending = None;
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
        mock.increment(CuDuration::from_millis(4));
        let car = world.world().entity(id);
        let p = car.get::<Position>().unwrap().0;
        let q = car.get::<Rotation>().unwrap().0;
        let v = car.get::<LinearVelocity>().unwrap().0;
        let omega = car.get::<AngularVelocity>().unwrap().0;
        let specific = q.inverse() * ((v - previous) * 250. + Vec3::Y * 9.80665);
        previous = v;
        let imu =
            ImuPayload::from_raw(sensor_axes(specific), sensor_axes(q.inverse() * omega), 20.);
        if step % 25 == 0 {
            let arm = q * Vec3::Y * 0.12;
            pending = Some((clock.now(), receiver(p + arm, v + omega.cross(arm))));
        }
        let mut command = None;
        let mut observed = None;
        running.run_one_iteration(&mut |event| match event {
            default::SimStep::Imu(CuTaskCallbackState::Process(_, out)) => {
                out.tov = Tov::Time(clock.now());
                out.set_payload(imu);
                SimOverride::ExecutedBySim
            }
            default::SimStep::Gnss(CuTaskCallbackState::Process(_, out)) => {
                if step % 25 == 10 && !(dropout && (500..600).contains(&tick)) {
                    let (stamp, fix) = pending.take().unwrap();
                    out.1.tov = Tov::Time(stamp);
                    out.1.set_payload(fix);
                    out.2.tov = Tov::Time(stamp);
                    out.2.set_payload(GnssAccuracy {
                        horizontal: Length::new::<meter>(0.02),
                        vertical: Length::new::<meter>(0.04),
                        speed: Velocity::new::<meter_per_second>(0.05),
                        ..Default::default()
                    });
                }
                SimOverride::ExecutedBySim
            }
            default::SimStep::Actuators(CuTaskCallbackState::Process(input, _)) => {
                command = input.payload().copied();
                SimOverride::ExecutedBySim
            }
            default::SimStep::Navigation(CuTaskCallbackState::Process(input, _)) => {
                observed = input.payload().cloned();
                SimOverride::ExecutedBySim
            }
            _ => SimOverride::ExecuteByRuntime,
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
    running.stop(&mut lifecycle)?;
    Ok(())
}
