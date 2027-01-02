use super::*;
use crate::control::actuation::{CommandDelay, DriveAdapter, controls};
use crate::lidar::{SimLaser, scan_time};
use crate::sensors::{TICK_US, feedback, specific_force};
use cu29::prelude::{CuContext, CuMsg, CuTask, CuTime, Tov};

#[test]
fn stationary_grid_scans_cover_one_second() {
    #[derive(Resource, Default)]
    struct Grid {
        ticks: u64,
        scans: u64,
        laser: SimLaser,
    }

    fn sample(
        spatial: SpatialQuery,
        pose: Single<(&Position, &Rotation), With<Car>>,
        mut grid: ResMut<Grid>,
    ) {
        let (p, q) = *pose;
        grid.ticks += 1;
        if let Some(scan) = grid.laser.sample(&spatial, p.0, q.0, LayerMask(0b10)) {
            grid.scans += 1;
            let now = CuTime::from_micros(grid.ticks * TICK_US);
            let Tov::Range(t) = scan_time(now) else {
                panic!("missing scan time")
            };
            assert_eq!(t.end.as_micros(), grid.scans * 25_000);
            assert_eq!((t.end - t.start).as_micros(), 18_750);
            assert_eq!(scan.ranges_mm.len(), 1081);
            for i in [180, 900] {
                assert!(
                    (1170..1230).contains(&scan.ranges_mm[i]),
                    "{i} {}",
                    scan.ranges_mm[i]
                );
            }
        }
    }

    let (mut app, _) = spawn_fixture(Some(track::spawn));
    advance(&mut app, HZ as usize);
    app.init_resource::<Grid>()
        .add_systems(FixedUpdate, sample.before(drive));
    advance(&mut app, HZ as usize);
    assert_eq!(app.world().resource::<Grid>().scans, 40);
}

#[test]
fn body_axes_and_wire_units() {
    let force = specific_force(Quat::IDENTITY, Vec3::NEG_Z / HZ as f32, Vec3::ZERO);
    let sample = feedback(-1., force, Vec3::Y);
    assert_eq!(
        sample.erpm,
        -crate::control::actuation::ERPM_PER_MPS.round() as i32
    );
    assert_eq!(sample.accel_g[0], 1. / 9.80665);
    assert!((sample.accel_g[2] - 1.).abs() < 0.0001);
    assert_eq!(sample.gyro_dps, [0., 0., 1_f32.to_degrees()]);
}

#[test]
fn drive_is_clamped_and_delayed_by_two_ticks() {
    let ctx = CuContext::new_with_clock();
    let command = CuMsg::new(Some(Controls {
        steer: 2.,
        pedal: -2.,
    }));
    let mut out = CuMsg::new(None);
    DriveAdapter.process(&ctx, &command, &mut out).unwrap();
    let mut queue = CommandDelay::default();
    *queue.slot(0) = controls(*out.payload().unwrap());
    assert_eq!(queue.command(1), Controls::default());
    assert_eq!(
        queue.command(2),
        Controls {
            steer: 1.,
            pedal: -1.
        }
    );
}

#[test]
fn lidar_grid() {
    let (mut app, _) = spawn_fixture(Some(track::spawn));
    app.insert_non_send(crate::navigation::Pilot::default())
        .add_systems(
            FixedUpdate,
            crate::navigation::automatic_input.before(drive),
        );
    #[cfg(feature = "twin")]
    super::replay::attach(&mut app);
    advance(&mut app, 251);
    let mut scans = 0;
    for _ in 0..250 {
        app.update();
        #[cfg(feature = "twin")]
        {
            app.world_mut()
                .non_send_mut::<crate::twin::Receiver>()
                .update();
            let pilot = app.world().non_send::<crate::navigation::Pilot>();
            let rx = app.world().non_send::<crate::twin::Receiver>();
            assert_eq!(rx.command, Some(pilot.issued()));
        }
        if let Some(scan) = &app
            .world()
            .non_send::<crate::navigation::Pilot>()
            .sensors
            .as_ref()
            .unwrap()
            .scan
        {
            if scans == 0 {
                for i in [180, 900] {
                    assert!(
                        (1170..1230).contains(&scan.ranges_mm[i]),
                        "{i} {}",
                        scan.ranges_mm[i]
                    );
                }
            }
            assert_eq!(scan.ranges_mm.len(), 1081);
            scans += 1;
        }
    }
    assert_eq!(scans, 40);
}
