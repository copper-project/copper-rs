use super::*;
use cu_gnss_payloads::GeodeticPosition;

fn task(arm: f64) -> GnssImu {
    let mut cfg = ComponentConfig::default();
    for (key, value) in [
        ("latitude_deg", 35.),
        ("longitude_deg", -120.),
        ("ellipsoid_m", 50.),
        ("yaw_deg", 0.),
        ("antenna_forward_m", arm),
        ("antenna_left_m", 0.),
        ("antenna_up_m", 0.),
    ] {
        cfg.set(key, value);
    }
    GnssImu::new(Some(&cfg), ()).unwrap()
}

fn fix(east: f64, ve: f32, vn: f32) -> GnssFixSolution {
    GnssFixSolution {
        fix_type: GnssFixType::Fix3D,
        gnss_fix_ok: true,
        differential_solution: true,
        carrier_solution: 2,
        invalid_llh: false,
        position: GeodeticPosition::from_degrees(35., -120. + east / 91288.),
        height_ellipsoid: Length::new::<meter>(50.),
        velocity_east: Velocity::new::<meter_per_second>(ve),
        velocity_north: Velocity::new::<meter_per_second>(vn),
        ..Default::default()
    }
}

fn tick(
    task: &mut GnssImu,
    ms: u64,
    ax: f32,
    rate: f32,
    measurement: Option<(u64, GnssFixSolution)>,
) -> Option<Navigation> {
    let (ctx, mock) = CuContext::new_mock_clock();
    mock.set_value(ms * 1_000_000);
    let mut imu = CuMsg::new(Some(ImuPayload::from_raw(
        [ax, 0., 9.80665],
        [0., 0., rate],
        20.,
    )));
    imu.tov = Tov::Time(ctx.now());
    let mut gps = CuMsg::new(None);
    let mut acc = CuMsg::new(None);
    if let Some((t, fix)) = measurement {
        gps.tov = Tov::Time(CuTime::from_millis(t));
        gps.set_payload(fix);
        acc.tov = gps.tov;
        acc.set_payload(GnssAccuracy {
            horizontal: Length::new::<meter>(0.02),
            vertical: Length::new::<meter>(0.04),
            speed: Velocity::new::<meter_per_second>(0.05),
            ..Default::default()
        });
    }
    let mut out = CuMsg::new(None);
    task.process(&ctx, &(&imu, &gps, &acc), &mut out).unwrap();
    if out.payload().is_some() {
        assert_eq!(out.tov, imu.tov);
    }
    out.payload_mut().take()
}

#[test]
fn delayed_fix_between_samples_replays_acceleration() {
    let mut t = task(0.);
    for ms in (0..100).step_by(4) {
        assert!(tick(&mut t, ms, 2., 0., None).is_none());
    }
    let n = tick(&mut t, 100, 2., 0., Some((50, fix(1., 10., 0.)))).unwrap();
    assert_eq!(n.fix_age, CuDuration::from_millis(50));
    assert!((n.east.get::<meter>() - 1.5025).abs() < 0.001);
    assert!((n.forward.get::<meter_per_second>() - 10.1).abs() < 0.001);
}

#[test]
fn course_is_not_heading_and_turning_antenna_is_not_sideslip() {
    let mut t = task(0.);
    let n = tick(&mut t, 0, 0., 0., Some((0, fix(0., 6., 3.)))).unwrap();
    assert!(n.sideslip_valid && (n.sideslip.get::<radian>() - 0.463648).abs() < 0.001);
    assert!(n.yaw.get::<radian>().abs() < 1e-6);
    let mut t = task(0.2);
    let n = tick(&mut t, 0, 0., 2., Some((0, fix(0.2, 0., 0.4)))).unwrap();
    assert!(n.east.get::<meter>().abs() < 0.001);
    assert!(n.left.get::<meter_per_second>().abs() < 0.001);
    assert!(!n.sideslip_valid);
}

#[test]
fn invalid_duplicate_future_and_outlier_fixes_do_not_extend_validity() {
    let mut t = task(0.);
    let mut float = fix(0., 0., 0.);
    float.carrier_solution = 1;
    assert!(tick(&mut t, 0, 0., 0., Some((0, float))).is_none());
    tick(&mut t, 4, 0., 0., Some((4, fix(0., 0., 0.)))).unwrap();
    for (ms, stamp) in [(8, 4), (12, 13), (16, 15)] {
        let n = tick(&mut t, ms, 0., 0., Some((stamp, fix(30., 0., 0.)))).unwrap();
        assert_eq!(n.fix_age, CuDuration::from_millis(ms - 4));
    }
    for ms in (20..=256).step_by(4) {
        assert_eq!(
            tick(&mut t, ms, 0., 0., Some((ms, float))).is_some(),
            ms <= 254
        );
    }
    assert!(tick(&mut t, 260, 0., 0., Some((250, fix(0., 0., 0.)))).is_some());
    assert!(tick(&mut t, 290, 0., 0., Some((290, fix(0., 0., 0.)))).is_none());
}

#[test]
fn restored_history_matches_uninterrupted_delayed_updates() {
    let mut t = task(0.);
    for ms in (0..=600).step_by(4) {
        tick(&mut t, ms, 0., 0.2, (ms == 0).then(|| (0, fix(0., 1., 0.))));
    }
    let mut buf = [0u8; 16384];
    let mut enc = bincode::enc::EncoderImpl::new(
        bincode::enc::write::SliceWriter::new(&mut buf),
        bincode::config::standard(),
    );
    t.freeze(&mut enc).unwrap();
    let mut restored = task(0.);
    let mut dec = bincode::de::DecoderImpl::new(
        bincode::de::read::SliceReader::new(&buf),
        bincode::config::standard(),
        (),
    );
    restored.thaw(&mut dec).unwrap();
    for ms in (604..=680).step_by(4) {
        let data = (ms % 40 == 4).then(|| (ms - 50, fix((ms - 50) as f64 * 0.001, 1., 0.)));
        let a = tick(&mut t, ms, 0., 0.2, data).unwrap();
        let b = tick(&mut restored, ms, 0., 0.2, data).unwrap();
        assert_eq!(a, b);
        if data.is_some() {
            assert_eq!(a.fix_age, CuDuration::from_millis(50));
        }
    }
}

#[test]
fn stationary_start_removes_gyro_offset_and_rejects_motion() {
    let mut t = task(0.);
    t.state.calibration = Some(Calibration::default());
    for ms in (0..2000).step_by(4) {
        assert!(tick(&mut t, ms, 0., 0.03, Some((ms, fix(0., 0., 0.)))).is_none());
    }
    tick(&mut t, 2000, 0., 0.03, Some((2000, fix(0., 0., 0.)))).unwrap();
    let n = tick(&mut t, 2004, 0., 0.03, None).unwrap();
    assert!(n.yaw.get::<radian>().abs() < 1e-7);
    let mut moving = task(0.);
    moving.state.calibration = Some(Calibration::default());
    tick(&mut moving, 0, 0., 0.2, None);
    assert!(moving.state.fault);
}
