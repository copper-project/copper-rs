//! Offline replay. Only navigation and issued commands enter the observers.
mod preview;
use super::*;
pub(super) use crate::optimizer::Optimizer;
use crate::{optimizer::*, predictor::State};
use cu_racing_driver::{predictor::Forecast, track::Drive};
use cu29::units::si::f32::Angle;
use std::{hint::black_box, time::Instant};
#[derive(Default)]
struct Errors {
    count: usize,
    sum: [f64; 4],
    worst: f32,
}
impl Errors {
    fn add(&mut self, pred: [f32; 5], actual: [f32; 5]) {
        let [x, y, yaw, speed, slip] = std::array::from_fn(|i| pred[i] - actual[i]);
        let degrees = |r: f32| r.sin().atan2(r.cos()).to_degrees();
        let pos = x.hypot(y);
        self.worst = self.worst.max(pos);
        for (total, error) in self
            .sum
            .iter_mut()
            .zip([pos, degrees(yaw), speed, degrees(slip)])
        {
            assert!(error.is_finite());
            *total += f64::from(error).powi(2);
        }
        self.count += 1;
    }
    fn rms(&self) -> [f64; 4] {
        assert!(self.count > 0);
        self.sum.map(|x| (x / self.count as f64).sqrt())
    }
}

const HORIZONS: [usize; 4] = [25, 60, 125, 250];
struct Replay {
    starts: Vec<(Estimate, Forecast)>,
    stats: [[Errors; 4]; 3],
}
fn compare(trace: &[Frame], m: &Model) -> Replay {
    let mut observer = Forecast::default();
    let mut hybrid = Estimate::default();
    let mut yaw = None;
    let mut stats: [[Errors; 4]; 3] = Default::default();
    let mut starts = Vec::new();
    for (i, f) in trace.iter().enumerate() {
        observer.state.observe(&f.nav, yaw);
        yaw = Some(observer.state.yaw);
        if i == 0 {
            hybrid.body.rotation = Quat::from_rotation_y(observer.state.yaw);
        }
        hybrid.observe(&observer.state);
        if i % 10 == 0 && i + 250 < trace.len() {
            starts.push((hybrid.clone(), observer.clone()));
            let (mut h, mut fast, mut b) = (hybrid.clone(), hybrid.clone(), observer.clone());
            for j in 1..=250 {
                let issued = trace[i + j - 1].command;
                h.issue::<FULL>(issued, m);
                fast.issue::<FAST>(issued, m);
                b.issue(issued);
                if let Some(k) = HORIZONS.iter().position(|&t| t == j) {
                    let actual = trace[i + j].truth;
                    let s = &b.state;
                    stats[0][k].add([s.east, s.north, s.yaw, s.forward, s.slip()], actual);
                    for (row, s) in stats[1..].iter_mut().zip([&h.body, &fast.body]) {
                        let v = s.rotation.inverse() * s.velocity;
                        row[k].add(
                            [
                                -s.position.z,
                                -s.position.x,
                                heading(s.rotation),
                                -v.z,
                                (-v.x).atan2((-v.z).max(0.5)),
                            ],
                            actual,
                        );
                    }
                }
            }
        }
        observer.issue(f.command);
        hybrid.issue::<FULL>(f.command, m);
    }
    eprintln!(
        "{} starts, RMS position m, yaw deg, forward m/s, slip deg, max position m",
        starts.len()
    );
    for (label, rows) in ["live", "hybrid", "fast"].into_iter().zip(&stats) {
        for (ticks, e) in HORIZONS.into_iter().zip(rows) {
            eprintln!("{label} {} ms {:.5?} {:.5}", ticks * 4, e.rms(), e.worst);
        }
    }
    Replay { starts, stats }
}

#[test]
#[ignore = "offline estimate replay and release timing"]
fn estimated_laps() -> CuResult<()> {
    let m = Model::default();
    for scenario in [Scenario::Mpcc, Scenario::TireLoss(7)] {
        let mut trace = Vec::new();
        let dry = scenario == Scenario::Mpcc;
        record(scenario, None, &mut trace)?;
        let Replay { starts, stats } = compare(&trace, &m);
        for model in &stats[1..] {
            for k in [1, 2, 3] {
                let [pos, yaw, ..] = model[k].rms();
                let baseline = stats[0][k].rms();
                assert!(pos < baseline[0] && yaw < baseline[1]);
            }
        }
        if dry {
            benchmark(&starts, &m);
        }
    }
    Ok(())
}

#[test]
fn estimated_slide() -> CuResult<()> {
    let trace = slide_trace()?;
    check_slide(&trace);
    Ok(())
}

fn slide_trace() -> CuResult<Vec<Frame>> {
    let (mut app, id) = fixture();
    let mut rig = Rig::new(Vec3::ZERO)?;
    let mut queue = [Drive::default(); 3];
    let mut trace = Vec::new();
    for t in 0..2200 {
        let applied = queue[t % 3];
        app.insert_resource(Controls {
            steer: applied.angle.get::<radian>() / 0.4189,
            pedal: applied.pedal,
        });
        app.update();
        let body = app.world().entity(id);
        let p = body.get::<Position>().unwrap().0;
        let q = body.get::<Rotation>().unwrap().0;
        let v = body.get::<LinearVelocity>().unwrap().0;
        let omega = body.get::<AngularVelocity>().unwrap().0;
        let response = rig.step(Sample {
            p,
            q,
            v,
            omega,
            dropout: false,
        })?;
        if t < 510 {
            continue;
        }
        let (steer, pedal) = match t {
            ..=799 => (0., 1.),
            800..=949 => (0.8, 1.),
            950..=1024 => (-0.7, 1.),
            1025..=1299 => (0., 0.5),
            1300..=1424 => (-0.8, 1.),
            1425..=1499 => (0.7, 1.),
            1500..=1699 => (0., 0.4),
            1700..=1824 => (0.4, -1.),
            _ => (0., 1.),
        };
        let command = Drive {
            angle: Angle::new::<radian>(steer * 0.4189),
            pedal,
        };
        queue[t % 3] = command;
        let local = q.inverse() * v;
        trace.push(Frame {
            nav: response.observed.unwrap(),
            command,
            utilization: 0.,
            truth: [
                -p.z,
                -p.x,
                heading(q),
                -local.z,
                (-local.x).atan2((-local.z).max(0.5)),
            ],
        });
    }
    let peak = trace
        .iter()
        .map(|f| f.truth[4].abs().to_degrees())
        .fold(0f32, f32::max);
    eprintln!("peak slip {peak}");
    assert!(peak > 20.);
    Ok(trace)
}

fn check_slide(trace: &[Frame]) {
    let replay = compare(trace, &Model::default());
    for model in &replay.stats[1..] {
        for e in model {
            let [pos, yaw, _, slip] = e.rms();
            assert!(pos < 0.025 && yaw < 0.5 && slip < 0.5, "{:?}", e.rms());
        }
    }
}

// Measure prediction only. Neither geometry nor objective evaluation is timed.
fn benchmark(starts: &[(Estimate, Forecast)], m: &Model) {
    let commands: [Drive; 15] = std::array::from_fn(|i| Drive {
        angle: Angle::new::<radian>((i % 5) as f32 * 0.15 - 0.30),
        pedal: [-1., 0., 1.][i / 5],
    });
    for ticks in [60, 125, 250] {
        for (label, steps) in [("live", 0), ("hybrid", FULL), ("fast", FAST)] {
            let mut times = Vec::with_capacity(starts.len() + 32);
            for (h, b) in starts.iter().take(32).chain(starts) {
                let start = Instant::now();
                if steps != 0 {
                    for c in black_box(commands) {
                        let mut estimate = h.clone();
                        if steps == FULL {
                            for _ in 0..ticks {
                                estimate.issue::<FULL>(c, m);
                            }
                        } else {
                            for _ in 0..ticks {
                                estimate.issue::<FAST>(c, m);
                            }
                        }
                        black_box(estimate);
                    }
                } else {
                    for c in black_box(commands) {
                        let mut forecast = b.clone();
                        for _ in 0..ticks {
                            forecast.issue(c);
                        }
                        black_box(forecast);
                    }
                }
                times.push(start.elapsed().as_secs_f64() * 1e6);
            }
            let samples = &mut times[32..];
            samples.sort_unstable_by(f64::total_cmp);
            let n = samples.len();
            let percentiles = [500, 990, 999, 1000].map(|p| samples[(p * n).div_ceil(1000) - 1]);
            let over = samples.iter().filter(|&&us| us > 4000.).count();
            eprintln!(
                "{label} {} ms, median batch/15 {:.2} us, batch us p50/99/99.9/max {percentiles:.2?}, >4ms {over}/{n}",
                ticks * 4,
                percentiles[0] / 15.
            );
        }
    }
}
#[test]
#[ignore = "offline closed-loop survey-only laps"]
fn survey_laps() -> CuResult<()> {
    for seed in [None, Some(7), Some(42), Some(2026)] {
        let ticks = run(Scenario::Pure(seed))?;
        assert!(ticks < 10819);
    }
    Ok(())
}
