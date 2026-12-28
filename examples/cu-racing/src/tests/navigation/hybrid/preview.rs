//! Variable control intervals and independent physics resolution.

use super::*;

const END: [usize; 5] = [50, 150, 375, 500, 750];
const KNOTS: usize = 48 + 20 + 18 + 15;

// Index by application time. The two commands already in flight are fixed.
// Alternating 12/13 ticks represents 50 ms without accumulating phase error.
fn boundary(k: usize) -> usize {
    match k {
        0..=48 => 2 + k,
        49..=68 => 50 + 5 * (k - 48),
        69..=86 => 150 + 25 * (k - 68) / 2,
        _ => 375 + 25 * (k - 86),
    }
}

type Plan = [Drive; KNOTS];

fn fit(trace: &[Frame]) -> Plan {
    std::array::from_fn(|k| {
        let frames = &trace[boundary(k) - 2..boundary(k + 1) - 2];
        let n = frames.len() as f32;
        Drive {
            angle: Angle::new::<radian>(
                frames
                    .iter()
                    .map(|f| f.command.angle.get::<radian>())
                    .sum::<f32>()
                    / n,
            ),
            pedal: frames.iter().map(|f| f.command.pedal).sum::<f32>() / n,
        }
    })
}

fn coordinates(s: &State) -> [f32; 5] {
    let v = s.rotation.inverse() * s.velocity;
    [
        -s.position.z,
        -s.position.x,
        heading(s.rotation),
        -v.z,
        (-v.x).atan2((-v.z).max(0.5)),
    ]
}

fn project(
    start: &Estimate,
    plan: &[Drive],
    m: &Model,
    coarse: bool,
    mut grade: Option<Grade>,
    mut observe: impl FnMut(usize, &State),
) {
    let mut s = start.body.clone();
    for c in start.pending {
        propagate(&mut s, c, 1, m, &mut grade).unwrap();
    }
    for (k, &c) in plan.iter().enumerate() {
        let begin = boundary(k);
        let end = boundary(k + 1);
        let stride = if coarse {
            match begin {
                0..50 => 1,
                50..150 => 2,
                150..375 => 3,
                _ => 4,
            }
        } else {
            1
        };
        let mut ticks = end - begin;
        while ticks > 0 {
            let step = ticks.min(stride);
            propagate(&mut s, c, step, m, &mut grade).unwrap();
            ticks -= step;
        }
        observe(end, &s);
    }
}

fn evaluate<'a>(
    trace: &[Frame],
    m: &Model,
    mut grade: Option<Grade<'a>>,
) -> Vec<(Estimate, Plan, Option<Grade<'a>>)> {
    let mut estimate = Estimate::default();
    let mut nav = cu_racing_driver::predictor::State::default();
    let mut stats: [[Errors; 5]; 6] = Default::default();
    let mut starts = Vec::new();
    for (i, f) in trace.iter().enumerate() {
        nav.observe(&f.nav, None);
        if i == 0 {
            estimate.body.rotation = Quat::from_rotation_y(nav.yaw);
        }
        estimate.observe(&nav);
        if i % 10 == 0 && i + 750 < trace.len() {
            let plan = fit(&trace[i..]);
            let mut replay = estimate.clone();
            let mut exact = [[0.; 5]; 5];
            let mut held = exact;
            for t in 1..=750 {
                replay.issue::<FAST>(trace[i + t - 1].command, m);
                if let Some(j) = END.iter().position(|&e| e == t) {
                    exact[j] = coordinates(&replay.body);
                    stats[0][j].add(exact[j], trace[i + t].truth);
                }
            }
            project(&estimate, &plan, m, false, None, |t, s| {
                if let Some(j) = END.iter().position(|&e| e == t) {
                    held[j] = coordinates(s);
                    stats[1][j].add(held[j], exact[j]);
                    stats[2][j].add(held[j], trace[i + t].truth);
                }
            });
            project(&estimate, &plan, m, true, None, |t, s| {
                if let Some(j) = END.iter().position(|&e| e == t) {
                    let p = coordinates(s);
                    stats[3][j].add(p, held[j]);
                    stats[4][j].add(p, trace[i + t].truth);
                }
            });
            if let Some(g) = &mut grade {
                g.gravity(estimate.body.position);
                project(&estimate, &plan, m, true, Some(*g), |t, s| {
                    if let Some(j) = END.iter().position(|&e| e == t) {
                        stats[5][j].add(coordinates(s), trace[i + t].truth);
                    }
                });
            }
            starts.push((estimate.clone(), plan, grade));
        }
        estimate.issue::<FULL>(f.command, m);
    }
    assert_eq!(stats[1][0].worst, 0.);
    assert_eq!(stats[3][0].worst, 0.);
    if grade.is_some() {
        for j in [2, 3, 4] {
            assert!(stats[5][j].rms()[0] < stats[4][j].rms()[0]);
        }
    }
    eprintln!(
        "{} starts, RMS position m, yaw deg, forward m/s, slip deg, max position m",
        starts.len()
    );
    for (label, row) in [
        "replay",
        "hold delta",
        "hold",
        "step delta",
        "preview",
        "grade",
    ]
    .into_iter()
    .zip(stats)
    {
        if row[0].count == 0 {
            continue;
        }
        for (t, e) in END.into_iter().zip(row) {
            eprintln!("{label} {} ms {:.5?} {:.5}", t * 4, e.rms(), e.worst);
        }
    }
    starts
}

#[test]
#[ignore = "offline three-second preview and timing"]
fn long_horizon() -> CuResult<()> {
    let m = Model::default();
    evaluate(&slide_trace()?, &m, None);
    let mut trace = Vec::new();
    record(Scenario::Mpcc, None, &mut trace)?;
    let course = crate::laguna::course();
    let starts = evaluate(
        &trace,
        &m,
        Some(Grade {
            road: &course.road,
            index: 0,
        }),
    );
    for (knots, coarse, with_grade) in [
        (91, true, true),
        (KNOTS, true, true),
        (KNOTS, true, false),
        (KNOTS, false, false),
    ] {
        let mut times = Vec::new();
        for (s, plan, grade) in starts.iter().take(20).chain(&starts) {
            let now = Instant::now();
            for j in 0..15 {
                let mut trial = *plan;
                trial[0].pedal = j as f32 / 7. - 1.;
                project(
                    s,
                    black_box(&trial[..knots]),
                    &m,
                    coarse,
                    if with_grade { *grade } else { None },
                    |_, state| {
                        black_box(state);
                    },
                );
            }
            times.push(now.elapsed().as_secs_f64() * 1e3);
        }
        let samples = &mut times[20..];
        samples.sort_unstable_by(f64::total_cmp);
        let n = samples.len();
        let percentiles = [500, 990, 999, 1000].map(|p| samples[(p * n).div_ceil(1000) - 1]);
        let over = samples.iter().filter(|&&ms| ms > 4.).count();
        eprintln!(
            "{} ms grade {with_grade} coarse {coarse}, 15 previews ms p50/99/99.9/max {percentiles:.3?}, >4ms {over}/{n}",
            boundary(knots) * 4
        );
    }
    Ok(())
}

#[test]
fn preview_preserves_delay_and_knot_times() {
    let mut state = Estimate::default();
    let m = Model::default();
    let plan = [Drive {
        angle: Angle::new::<radian>(0.12),
        pedal: 1.,
    }; KNOTS];
    let mut i = 0;
    let initial = state.clone();
    for _ in 0..2 {
        state.issue::<FAST>(plan[0], &m);
    }
    assert_eq!(state.body.motor.current, 0.);
    project(&initial, &plan, &m, true, None, |t, s| {
        assert_eq!(t, boundary(i + 1));
        if t <= 50 {
            state.issue::<FAST>(plan[i], &m);
            assert_eq!(s.position, state.body.position);
            assert_eq!(s.motor.current, state.body.motor.current);
        }
        i += 1;
    });
    assert_eq!(i, KNOTS);
    assert_eq!(
        [0, 48, 68, 86, 91, KNOTS].map(boundary),
        [2, 50, 150, 375, 500, 750]
    );
}
