mod drift;
mod hybrid;
use super::{Controls, fixture};
use crate::navigation::{Response, Rig, Sample};
use avian3d::prelude::{AngularVelocity, LinearVelocity, Position, Rotation};
use bevy::prelude::{Quat, Vec3, Vec3Swizzles};
use cu29::prelude::*;
use cu29::units::si::{angle::radian, length::meter, velocity::meter_per_second};

#[test]
fn estimate_slide_from_delayed_rtk_and_imu() -> CuResult<()> {
    run(Scenario::Slide).map(drop)
}

#[test]
fn contouring_lap() -> CuResult<()> {
    run(Scenario::Mpcc).map(drop)
}

#[test]
fn predictive_lap() -> CuResult<()> {
    run(Scenario::Mpc).map(drop)
}

#[test]
fn autonomous_lap() -> CuResult<()> {
    let baseline = run(Scenario::Center)?;
    let racing = run(Scenario::Lap)?;
    assert!(racing < baseline, "racing {racing}, center {baseline}");
    Ok(())
}

#[test]
fn seeded_grip_laps() -> CuResult<()> {
    for seed in [7, 42, 2026] {
        run(Scenario::TireLoss(seed))?;
    }
    Ok(())
}

#[test]
fn brake_on_rtk_dropout() -> CuResult<()> {
    run(Scenario::Dropout).map(drop)
}

#[derive(PartialEq)]
enum Scenario {
    Pure(Option<u32>),
    Mpcc,
    Mpc,
    Slide,
    Lap,
    Center,
    TireLoss(u32),
    Dropout,
}

// Independent tire and body scoring on the dense road. Project onto
// nearby segments around the current gate, including across the lap seam.
fn clearance(
    road: &[crate::track::Section],
    gate: usize,
    point: Vec3,
) -> (f32, Option<(usize, f32)>) {
    let mut best = f32::INFINITY;
    let mut index = 0;
    for j in gate + road.len() - 10..gate + road.len() + 10 {
        let a = road[j % road.len()].center.xz();
        let d = road[(j + 1) % road.len()].center.xz() - a;
        let p = point.xz() - a;
        let t = (p.dot(d) / d.length_squared()).clamp(0., 1.);
        let ds = (p - t * d).length_squared();
        if ds < best {
            best = ds;
            index = j % road.len();
        }
    }
    let side = (point - road[index].center).dot(road[index].right).signum();
    let curb = crate::track::curb(road, index, side);
    let reach = best.sqrt() - 1.04;
    (
        if curb { 0.16 - reach } else { -reach },
        (reach > 0. && crate::track::inside_curb(road, index, side)).then_some((index, reach)),
    )
}

fn run(scenario: Scenario) -> CuResult<usize> {
    simulate(scenario, None)
}

fn simulate(scenario: Scenario, sector: Option<&mut drift::Sector>) -> CuResult<usize> {
    record(scenario, sector, &mut Vec::new())
}

fn record(
    scenario: Scenario,
    mut sector: Option<&mut drift::Sector>,
    trace: &mut Vec<Frame>,
) -> CuResult<usize> {
    let lap = scenario != Scenario::Slide;
    let dropout = scenario == Scenario::Dropout;
    let (mut world, id) = if lap {
        super::build_fixture(Some(crate::track::spawn))
    } else {
        fixture()
    };
    if let Scenario::TireLoss(seed) | Scenario::Pure(Some(seed)) = scenario {
        world.insert_resource(crate::grip::Grip(Some(seed)));
        eprintln!("grip seed {seed}");
    }

    // Six 10 m sections where the original line induced repeated reversals.
    // Integrate each yaw direction separately, including between gates.
    const STRAIGHTS: [usize; 6] = [800, 1300, 1700, 2100, 2200, 3400];
    let mut turns = [[0_f32; 2]; STRAIGHTS.len()];
    let mut worst_loss = 0_f32;
    let mut queue = [Controls::default(); 3];
    let mut gate = 1;
    let mut last_position = Vec3::ZERO;
    let reference: Vec<_> = cu_racing_driver::track::racing_curve(5)
        .map(|[east, north]| Vec3::new(-north, 0., -east))
        .collect();
    let mut crossings = Vec::new();
    let mut wide = [f32::NAN; 12];
    let mut localization = [f32::NAN; 12];
    let mut squared = 0_f32;
    let mut tread = [0_f32; 12];
    let mut ray = [0_f32; 12];
    let mut tire_margin = f32::INFINITY;
    let mut body_margin = f32::INFINITY;
    let mut max_error = 0f32;
    let initial = world.world().get::<LinearVelocity>(id).unwrap().0;
    let mut rig = if matches!(scenario, Scenario::Center | Scenario::Mpc | Scenario::Lap) {
        let mut config = read_configuration("navigation.ron")?;
        let graph = config.get_graph_mut(None)?;
        let driver = graph.get_node_id_by_name("driver").unwrap();
        let node = graph.get_node_mut(driver).unwrap();
        node.set_param(
            "controller",
            if scenario == Scenario::Mpc {
                "mpc"
            } else {
                "pursuit"
            }
            .to_owned(),
        );
        if scenario == Scenario::Center {
            node.set_param("path", "center".to_owned());
        }
        Rig::build(initial, Some(config))?
    } else {
        Rig::new(initial)?
    };
    let mut pure = matches!(scenario, Scenario::Pure(_)).then(hybrid::Optimizer::new);
    let mut peak = 0f32;
    let mut peak_slip = 0f32;
    let mut powered_slide = 0usize;
    let mut full = 0usize;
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
            peak = peak.max(v.length());
            let c = if let Some(ctrl) = &mut pure {
                let body = q.inverse() * v;
                let slip = if body.xz().length() >= 1. {
                    (-body.x).atan2(-body.z).abs().to_degrees()
                } else {
                    0.
                };
                peak_slip = peak_slip.max(slip);
                if queue[tick % 3].pedal >= 0.99 {
                    full += 1;
                    powered_slide += usize::from(slip > 15.);
                }
                ctrl.drive(observed.as_ref().expect("localization"))
                    .expect("valid forecast")
            } else {
                command.unwrap_or_else(|| panic!("no drive at {tick}, gate {gate}, {observed:?}"))
            };
            if dropout {
                if tick == 500 {
                    eprintln!("dropout begins at {} m/s", v.length());
                    assert!(v.length() > 8.);
                }
                // Last fix was sampled at tick 475. Exceed 180 ms at tick 521.
                if tick >= 521 {
                    assert_eq!(c.pedal, -1.);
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
            if matches!(
                scenario,
                Scenario::Lap | Scenario::Mpcc | Scenario::TireLoss(_)
            ) {
                let nose = q * Vec3::NEG_Z;
                let body = q.inverse() * v;
                trace.push(Frame {
                    nav: observed.clone().unwrap(),
                    command: c,
                    utilization: car.get::<crate::car::Car>().unwrap().motor.utilization,
                    truth: [
                        -p.z,
                        -p.x,
                        (-nose.x).atan2(-nose.z),
                        -body.z,
                        (-body.x).atan2((-body.z).max(0.5)),
                    ],
                });
            }
            if matches!(scenario, Scenario::Mpcc | Scenario::TireLoss(_)) && trace.len() >= 2 {
                let i = trace.len() - 1;
                let delta = trace[i].truth[2] - trace[i - 1].truth[2];
                let yaw = delta.sin().atan2(delta.cos());
                for (start, totals) in STRAIGHTS.into_iter().zip(&mut turns) {
                    if (start..start + 100).contains(&gate) {
                        totals[usize::from(yaw > 0.)] += yaw.abs();
                    }
                }
            }
            queue[tick % 3] = Controls {
                steer: c.angle.get::<radian>() / 0.4189,
                pedal: c.pedal,
            };
            // Score each oriented cross-section in order using only the external road.
            let course = world.world().resource::<crate::laguna::Course>();
            let road = &course.road;
            let section = road[gate % road.len()];
            let forward = Vec3::Y.cross(section.right);
            let offset = p - section.center;
            let error = offset.dot(section.right).abs();
            max_error = max_error.max(error);
            // The tire mesh has a 48 mm tread. Check both shoulders at
            // each suspension contact, including steering and chassis roll.
            for (i, wheel) in car
                .get::<crate::car::Car>()
                .unwrap()
                .wheels
                .iter()
                .enumerate()
            {
                if wheel.load > 0. {
                    worst_loss = worst_loss.max(wheel.grip_loss);
                }
                let contact = crate::car::mount(i) - Vec3::Y * wheel.travel;
                if let Some((j, reach)) = clearance(road, gate, p + q * contact).1
                    && wheel.load > 0.
                {
                    let k = (0..12)
                        .min_by_key(|&k| course.turns[k].abs_diff(j))
                        .unwrap();
                    ray[k] = ray[k].max(reach);
                }
                let shoulder = Quat::from_rotation_y(wheel.steer) * Vec3::X * 0.024;
                for edge in [contact - shoulder, contact + shoulder] {
                    let point = p + q * edge;
                    let (margin, hit) = clearance(road, gate, point);
                    tire_margin = tire_margin.min(margin);
                    if let Some((j, reach)) = hit
                        && wheel.load > 0.
                    {
                        let k = (0..12)
                            .min_by_key(|&k| course.turns[k].abs_diff(j))
                            .unwrap();
                        tread[k] = tread[k].max(reach);
                    }
                }
            }
            for x in [-0.155, 0.155] {
                for z in [-0.30, 0., 0.30] {
                    body_margin =
                        body_margin.min(clearance(road, gate, p + q * Vec3::new(x, 0., z)).0);
                }
            }
            let crossed =
                offset.dot(forward) >= 0. && (last_position - section.center).dot(forward) < 0.;
            if let Some(trial) = sector.as_deref_mut()
                && let Some(elapsed) = trial.sample(
                    crossed.then_some(gate),
                    course,
                    trace,
                    &mut queue[tick % 3],
                    omega.y,
                    tire_margin.min(body_margin),
                )
            {
                return Ok(elapsed);
            }
            assert!(
                tire_margin > 0. && body_margin > 0.,
                "exit at {tick}, gate {gate}, tire {tire_margin}, body {body_margin}"
            );
            if crossed {
                if !dropout && scenario != Scenario::Center && pure.is_none() {
                    // Compare at the same road cross-section, independent of speed
                    // or steering lookahead. Both traces cross the plane between samples.
                    let crossing = |a: Vec3, b: Vec3| {
                        let t = (section.center - a).dot(forward) / (b - a).dot(forward);
                        a.lerp(b, t)
                    };
                    let count = reference.len();
                    // Five samples per station match the scorer spacing except
                    // for the last interval, which spans seven sections.
                    let target = (gate + count - 6..gate + count + 5)
                        .find_map(|j| {
                            let a = reference[j % count];
                            let b = reference[(j + 1) % count];
                            ((a - section.center).dot(forward) < 0.
                                && (b - section.center).dot(forward) >= 0.)
                                .then(|| crossing(a, b))
                        })
                        .expect("racing line crosses the scoring gate");
                    let delta = (crossing(last_position, p) - target).dot(section.right);
                    squared += delta * delta;
                    if let Some(k) = course.turns.iter().position(|&s| s == gate) {
                        let side = road[gate + 15]
                            .right
                            .cross(road[gate - 15].right)
                            .y
                            .signum();
                        wide[k] = -side * delta;
                        let n = observed.as_ref().unwrap();
                        let estimate =
                            Vec3::new(-n.north.get::<meter>(), 0., -n.east.get::<meter>());
                        localization[k] = -side * (estimate - p).dot(section.right);
                    }
                }
                if matches!(scenario, Scenario::Mpcc | Scenario::TireLoss(_)) {
                    crossings.push(trace.len() - 1);
                }
                gate += 1;
                if gate > road.len() {
                    eprintln!(
                        "lap {tick} ticks, peak speed {peak}, peak center offset {max_error} m, tire margin {tire_margin} m, body margin {body_margin} m"
                    );
                    eprintln!(
                        "Peak inside curb overlap in meters, tread shoulder {tread:?}, contact center {ray:?}"
                    );
                    if let Scenario::TireLoss(seed) | Scenario::Pure(Some(seed)) = scenario {
                        eprintln!("seed {seed} peak grip loss {worst_loss}");
                        assert!((0.10..=0.15).contains(&worst_loss));
                    } else {
                        assert_eq!(worst_loss, 0.);
                    }

                    if let Some(ctrl) = pure {
                        eprintln!(
                            "peak actual slip {peak_slip:.2} deg, full power {} ms including {} ms above 15 deg",
                            full * 4,
                            powered_slide * 4
                        );
                        ctrl.report();
                        return Ok(tick);
                    }
                    if scenario != Scenario::Center {
                        let rms = (squared / road.len() as f32).sqrt();
                        eprintln!(
                            "cross-track RMS {rms} m, signed apex offsets (+ wide) {wide:?}, lateral localization errors {localization:?}"
                        );
                        if scenario == Scenario::Mpc {
                            assert!(rms < 0.01);
                        }
                        if matches!(scenario, Scenario::Mpcc | Scenario::TireLoss(_)) {
                            assert!(rms < 0.012 && peak > 12.);
                            score_exits(trace, &crossings, course.turns);
                            assert!(tick < 10900, "standing lap took {tick} ticks");
                        }
                        assert!(rms < 0.025 && wide.iter().all(|d| d.abs() < 0.045));
                        assert!(localization.iter().all(|d| d.abs() < 0.02));
                    }
                    if scenario == Scenario::Center {
                        assert!(max_error < 0.2);
                    } else {
                        assert!(body_margin > 0.08 && tire_margin > 0.08);
                        assert!(tread.iter().filter(|x| **x > 0.).count() >= 8);
                    }
                    if matches!(scenario, Scenario::Mpcc | Scenario::TireLoss(_)) {
                        // The smaller of the two totals is yaw undone within
                        // the section. A smooth one-way bend contributes zero.
                        let reversed = turns.map(|[left, right]| left.min(right).to_degrees());
                        eprintln!("Reversed yaw per straight in degrees {reversed:?}");
                        if scenario == Scenario::Mpcc {
                            assert!(reversed.iter().all(|&angle| angle < 1.));
                        }
                    }
                    if !trace.is_empty() {
                        score_predictions(trace);
                    }
                    return Ok(tick);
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
    if lap && !dropout {
        panic!("timeout gate {gate}, peak offset {max_error}");
    } else if scenario == Scenario::Slide {
        assert!(peak > 0.7, "exercise a real slide, peak {peak}");
    }

    Ok(0)
}

struct Frame {
    nav: cu_gnss_imu::Navigation,
    command: cu_racing_driver::track::Drive,
    utilization: f32,
    truth: [f32; 5],
}

// Compare at fixed road gates, even when the fastest line moves the
// speed minimum. Each entry is the first sample past gate index + 1.
fn score_exits(trace: &[Frame], crossings: &[usize], turns: [usize; 12]) {
    for (k, gate) in turns.into_iter().enumerate() {
        let start = gate - 1;
        let exit = &trace[crossings[start]..=crossings[start + 50]];
        let full = exit
            .windows(25)
            .position(|w| w.iter().all(|f| f.command.pedal >= 0.99))
            .map(|i| i * 4);
        let grip = 100. * exit.iter().map(|f| f.utilization).sum::<f32>() / exit.len() as f32;
        let slip = exit
            .iter()
            .map(|f| f.truth[4].abs())
            .fold(0_f32, f32::max)
            .to_degrees();
        let turn = [
            "1", "2", "3", "4", "5", "6", "7", "8", "8A", "9", "10", "11",
        ][k];
        eprintln!(
            "T{turn} +5 m in {} ms, {:.2} to {:.2} m/s, sustained full power {}, peak slip {slip:.1} deg, mean grip {grip:.1}%",
            (exit.len() - 1) * 4,
            exit[0].truth[3],
            exit.last().unwrap().truth[3],
            full.map_or_else(|| "absent".to_owned(), |ms| format!("at {ms} ms"))
        );

        // Both slow hairpins must convert the extra throttle into speed.
        if turn == "2" || turn == "11" {
            let (deadline, speed) = if turn == "2" { (920, 5.8) } else { (650, 7.2) };
            assert!(full.is_some_and(|ms| ms <= deadline), "T{turn} throttle");
            assert!(exit.last().unwrap().truth[3] > speed, "T{turn} speed");
        }
    }
}

// Condition each open-loop rollout on the recorded inputs. No subsequent
// fixes or plant measurements enter the model during the forecast.
fn score_predictions(trace: &[Frame]) {
    use cu_racing_driver::predictor::Forecast;
    let mut observer = Forecast::default();
    let mut sum = [[0f32; 4]; 3];
    let mut worst = [0f32; 3];
    let mut samples = 0;
    let mut yaw = None;
    for (i, frame) in trace.iter().enumerate() {
        observer.state.observe(&frame.nav, yaw);
        yaw = Some(observer.state.yaw);
        if i % 25 == 0 && i + 125 < trace.len() {
            samples += 1;
            let mut forecast = observer.clone();
            let mut previous = [0.; 5];
            for j in 1..=125 {
                forecast.issue(trace[i + j - 1].command);
                let s = &forecast.state;
                let target = trace[i + j].truth;
                let angle = |x: f32| x.sin().atan2(x.cos());
                let errors = [
                    s.east - target[0],
                    s.north - target[1],
                    angle(s.yaw - target[2]),
                    s.forward - target[3],
                    angle(s.slip() - target[4]),
                ];
                if let Some(k) = [25, 63, 125].iter().position(|&t| t == j) {
                    // Interpolate residuals at 250 ms, halfway between ticks.
                    let [x, y, h, u, b] = if j == 63 {
                        std::array::from_fn(|a| 0.5 * (previous[a] + errors[a]))
                    } else {
                        errors
                    };
                    let position = x.hypot(y);
                    worst[k] = worst[k].max(position);
                    for (acc, e) in sum[k].iter_mut().zip([position, h, u, b]) {
                        *acc += e * e;
                    }
                }
                previous = errors;
            }
        }
        observer.issue(frame.command);
    }
    assert!(samples > 400);
    for (k, ms) in [100, 250, 500].into_iter().enumerate() {
        let rms = sum[k].map(|s| (s / samples as f32).sqrt());
        eprintln!(
            "forecast {ms} ms RMS [m, rad, m/s, slip rad] {rms:?}, worst position {} m",
            worst[k]
        );
        assert!(rms[0] < [0.008, 0.03, 0.11][k] && rms[1] < 0.12 && rms[2] < 0.32 && rms[3] < 0.05);
    }
}
