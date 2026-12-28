//! External camera and servo adapters for the headless straight-line test.
use super::{Controls, advance, fixture};
use avian3d::prelude::{Position, Rotation};
use bevy::prelude::{Quat, Vec3};
use cu_sensor_payloads::{CuImage, CuImageBufferFormat};
use cu29::prelude::*;
use cu29::units::si::angle::radian;

#[expect(
    dead_code,
    reason = "Copper validates the endpoint type in generated code"
)]
type Camera = cu29::simulation::CuSimSrcTask<CuImage<Vec<u8>>>;
#[expect(
    dead_code,
    reason = "Copper validates the endpoint type in generated code"
)]
type Servo = cu29::simulation::CuSimSinkTask<(cu_racing_driver::Steering,)>;

#[copper_runtime(config = "copperconfig.ron", sim_mode = true)]
struct Racing {}

/// Pinhole projection of two infinite, 4 cm wide stripes on the skidpad.
/// The camera is above the rear axle. Only pixels leave this adapter.
fn camera(position: Vec3, rotation: Quat) -> CuImage<Vec<u8>> {
    let origin = position + rotation * Vec3::new(0., 0.126, 0.17145);
    let format = CuImageBufferFormat {
        width: 320,
        height: 180,
        stride: 324,
        pixel_format: *b"GRAY",
    };
    let mut pixels = vec![48; 324 * 180];
    for (v, row) in pixels.as_chunks_mut::<324>().0.iter_mut().enumerate() {
        for (u, pixel) in row[..320].iter_mut().enumerate() {
            let ray = rotation * Vec3::new(u as f32 + 0.5 - 160., 90. - v as f32, -200.);
            if ray.y < 0. {
                let x = origin.x - origin.y * ray.x / ray.y;
                if (1.0..1.04).contains(&x.abs()) {
                    *pixel = 235;
                }
            }
        }
    }
    CuImage::new(format, CuHandle::new_detached(pixels))
}

#[test]
fn follows_paint_with_delayed_frames() -> CuResult<()> {
    let (clock, mock) = RobotClock::mock();
    let mut lifecycle = |_: default::SimStep| SimOverride::ExecuteByRuntime;
    let app = Racing::builder()
        .with_clock(clock.clone())
        .with_sim_callback(&mut lifecycle)
        .build()?;
    let mut running = app.start(&mut lifecycle)?;
    for offset in [-0.15, 0.15] {
        let (mut world, car) = fixture();
        world.world_mut().get_mut::<Position>(car).unwrap().0.x = offset;
        for frame_index in 0..150 {
            let body = world.world().entity(car);
            let frame = camera(
                body.get::<Position>().unwrap().0,
                body.get::<Rotation>().unwrap().0,
            );
            let stamp = clock.now();
            advance(&mut world, 5);
            mock.increment(CuDuration::from_millis(20));
            let mut steer = None;
            let mut image = Some(frame);
            running.run_one_iteration(&mut |step| match step {
                default::SimStep::Camera(CuTaskCallbackState::Process(_, out)) => {
                    out.tov = Tov::Time(stamp);
                    out.set_payload(image.take().unwrap());
                    SimOverride::ExecutedBySim
                }
                default::SimStep::Servo(CuTaskCallbackState::Process(input, _)) => {
                    assert_eq!(input.tov, Tov::Time(stamp));
                    steer = input.payload().map(|s| s.angle.get::<radian>() / 0.4189);
                    SimOverride::ExecutedBySim
                }
                _ => SimOverride::ExecuteByRuntime,
            })?;
            let steer = steer.expect("lost lane");
            if frame_index == 0 {
                assert!(
                    steer * offset > 0.,
                    "first correction must point toward center"
                );
            }
            world.insert_resource(Controls { steer, pedal: 0.12 });
        }
        let end = world.world().get::<Position>(car).unwrap().0;
        assert!(
            end.x.abs() < 0.05 && end.z < -3.,
            "offset {offset}, finish {end:?}"
        );
    }
    running.stop(&mut lifecycle)?;
    Ok(())
}
