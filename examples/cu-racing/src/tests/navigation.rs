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
    let (clock, mock) = RobotClock::mock();
    let mut lifecycle = |_: default::SimStep| SimOverride::ExecuteByRuntime;
    let app = NavigationApp::builder()
        .with_clock(clock.clone())
        .with_sim_callback(&mut lifecycle)
        .build()?;
    let mut running = app.start(&mut lifecycle)?;
    let (mut world, id) = fixture();
    let mut previous = world.world().get::<LinearVelocity>(id).unwrap().0;
    let mut pending = None;
    let mut peak = 0f32;
    for tick in 0..1450 {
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
        if tick % 25 == 0 {
            let arm = q * Vec3::Y * 0.12;
            pending = Some((clock.now(), receiver(p + arm, v + omega.cross(arm))));
        }
        let mut observed = None;
        running.run_one_iteration(&mut |step| match step {
            default::SimStep::Imu(CuTaskCallbackState::Process(_, out)) => {
                out.tov = Tov::Time(clock.now());
                out.set_payload(imu);
                SimOverride::ExecutedBySim
            }
            default::SimStep::Gnss(CuTaskCallbackState::Process(_, out)) => {
                if tick % 25 == 10 {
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
            default::SimStep::Navigation(CuTaskCallbackState::Process(input, _)) => {
                observed = input.payload().cloned();
                SimOverride::ExecutedBySim
            }
            _ => SimOverride::ExecuteByRuntime,
        })?;
        if tick < 10 {
            assert!(observed.is_none());
            continue;
        }
        let n = observed.unwrap_or_else(|| panic!("lost localization at {tick}"));
        assert_eq!(
            n.fix_age,
            CuDuration::from_millis(40 + (tick - 10) % 25 * 4)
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
    assert!(peak > 0.7, "exercise a real slide, peak {peak}");
    running.stop(&mut lifecycle)?;
    Ok(())
}
