# Laguna Seca lap-time history

Best verified interactive flying lap is **32.632 s**. The headless
fixed-line benchmark is **32.699 s**. Times are simulated seconds. The
first race lap begins at race handoff. Flying laps start and end at grid
crossings. The survey is outside the timed laps.
Earlier standing starts and different vehicle and sensor models are
separate benchmarks.

## Interactive records

| Date | Revision | Setup | Race lap | Flying (s) |
|---|---|---|---:|---:|
| 2026-12-28 | `65f93df6c4b` | Dry MPCC, fully optimized line after five background updates | 6 | **32.632** |

Verified against `logs/racer.copper`. The final line update landed during
the first race lap. The record is 0.067 s faster than the headless
fixed-line benchmark.

## Early development

Dry runs unless stated otherwise. The revisions preserve the setup and
validation results for each change.

| Change | Standing lap (s) | Flying lap (s) | What changed |
|---|---:|---:|---|
| [RTK/IMU pursuit](https://github.com/copper-project/copper-rs/commit/2bb583c1b49) | 77.944 → 75.196 | — | At 5 m/s, changed the reference from centerline to surveyed racing line. |
| [Whole-lap offset solve](https://github.com/copper-project/copper-rs/commit/5c04e2a115c) | 75.196 → 74.844 | — | Optimized offsets around the closed loop. |
| [Continuous spline pursuit](https://github.com/copper-project/copper-rs/commit/ef97fc7b7a1) | 77.916 center / 74.848 line | — | Sampled a continuous periodic racing line. |
| [Curvature speed and braking preview](https://github.com/copper-project/copper-rs/commit/5c4d0518102) | 74.720 at 5 m/s / 60.572 at 7 m/s | 59.608, 59.604 | Raised the speed target with curvature-limited speed and backward braking preview. Centerline at 7 m/s took 67.840 s. |
| [Grip repeatability](https://github.com/copper-project/copper-rs/commit/c0221467c69) | 60.580, 60.588, 60.584 | — | Grip seeds 7, 42 and 2026 at the 7 m/s target. |
| [Feedforward and curb-aware line](https://github.com/copper-project/copper-rs/commit/82cf4b2f199) | 60.572 → 60.404 → 58.760 | — | Sideslip and curvature feedforward improved the old line first. The revised line then moved closer to apexes. Centerline at 7 m/s took 67.728 s. |
| [Pursuit speed sweep](https://github.com/copper-project/copper-rs/commit/a35c0551557) | 54.780 | — | At 12 m/s and a nonbinding cap, finished with 4.67 cm RMS versus 2.38 cm at the 58.760 s baseline. |
| [Bounded steering and pedal MPC](https://github.com/copper-project/copper-rs/commit/2d7253588e2) | 58.800 | — | Similar time to capped pursuit, with 4.60 mm RMS error versus 23.8 mm. |
| [Progress-based MPCC](https://github.com/copper-project/copper-rs/commit/f14df084bd2) | 58.612 | — | Optimized progress with the speed cap still in place. |
| [Speed ceilings removed](https://github.com/copper-project/copper-rs/commit/cda17e78454) | 53.632 | — | Let the optimizer and drivetrain exceed the previous caps. |
| [Full pedal travel and uncapped tuning](https://github.com/copper-project/copper-rs/commit/7f2b07172fd) | 58.636 capped / 44.832 uncapped | — | Dry uncapped peak rose to 12.84 m/s. Seeds 7, 42 and 2026 took 44.840 s. An alternate tuning trial ran 44.140 s dry. |
| [Smoother references and slide experiments](https://github.com/copper-project/copper-rs/commit/2f0cd7931e6) | 45.160 original / 43.852 smoothed / 43.848 refined / 43.592 time-only | — | Smoothed the line. The fastest time-only trial retained more heading reversals. |
| [Two-second online optimization](https://github.com/copper-project/copper-rs/commit/eb06eda3b3d) | 43.276 → 36.592 | — | Replaced line-based control with predictive steering and pedal search. Seeded standing laps were 36.396, 35.872 and 36.416 s. |

## Recent dry survey-to-race runs

Recovered from benchmark output. A dash means the timing was unavailable
or the lap did not finish. Contacts cover both timed race laps when available.

| Reference and MPCC change | First race (s) | Flying (s) | Outcome |
|---|---:|---:|---|
| Geometric seed, previous lateral cost | 35.440 | 33.920 | Baseline for whole-lap search. |
| Time-optimized line, previous lateral cost | 35.436 | 35.029 | +1.109 s flying against the seed with the same cost. Corkscrew contact. |
| Time-optimized line, attempted wall inset | 34.636 | — | Second race lap did not finish. |
| Fourth-power lateral cost, weight 4 | — | — | No timed finish. |
| Fourth-power lateral cost, weight 8 | 36.044 | — | Second race lap did not finish. |
| Fourth-power lateral cost, weight 17 | 33.441 | 33.540 | Three contacts. |
| Fourth-power lateral cost, weight 24 | — | — | No timed finish. |
| Fourth-power lateral cost, weight 32 | 33.674 | 32.761 | Zero contacts. |
| Fourth-power lateral cost, weight 48, line solved before race | 33.897 | **32.699** | Zero contacts in the timed laps. A longer run repeated these times and stalled on lap three facing across the line at roughly 94°. |
| First anytime trial with bounded updates | 44.218 | 33.314 | Two contacts near the Corkscrew. |
| Anytime search with cached segment geometry | 35.008 | 33.686 | Zero contacts. +0.987 s flying against the fully optimized fixed-line run. |

The offline model estimated **37.845 s** for the seed and **33.826 s**
for the refined line in the original comparison. These are candidate
scores rather than measured laps.

## Anytime comparison

With the same code, dry surface, survey and MPCC calibration, starting on
the fully optimized fixed line reproduced **32.699 s**. Two anytime runs
took **33.183 s** and **33.438 s**. Both adopted three updates and finished
with a reference up to **0.264 m** away from the fully optimized line.

Both anytime flying laps lost time before the Corkscrew sector
(0.372–0.518 s) and after it (0.202–0.385 s). The timed Corkscrew sector
itself was 0.089–0.163 s quicker. One run touched a rail on that lap.
The 33.686 s run predates the sector measurements, so its visible pause
has no measured split. The A/B isolates the line delivery policy as a
source of the regression. It includes both the line changes during the
first lap and the incomplete refinement used on the flying lap.

### Distance-aligned follow-up

Two clean anytime runs on the same fixture took **33.387 s** and
**33.200 s** and finished on identical reference points. The fully
optimized fixed line repeated **32.699 s**. Through the wide Corkscrew
sector both anytime runs gained about 0.045 s. The largest recurring
losses were on the approaches to T2 (0.103–0.233 s), T5
(0.180–0.187 s) and T10 (0.119–0.231 s), and from T11 to the grid
(0.125–0.131 s). At 285 m in the 33.387 s run, the MPCC coasted at
10.1 m/s while the fixed-line car was still on throttle at 12.8 m/s.

Loading the exact captured anytime line at race handoff and holding it
fixed gave **33.999 s** with zero rail contacts. The same incomplete line
can lose 1.300 s even when held fixed. How the car enters the flying lap
also matters: the two live runs differed by 0.187 s with identical final
line geometry. The original 33.686 s run has lap totals only.

## Repeatable comparison

Run from `examples/cu_racing`. The benchmark prints times, rail contacts,
active line updates and the largest distance between the active line at
the finish and the full-search result. Its sectors end 25 m before T8,
5 m after T8A and at the grid. Run anytime tests sequentially for
comparisons. The worker uses wall time while the headless simulator
advances in 4 ms ticks, so update timing can vary.

```sh
cargo test --release -p cu-racing --bin cu-racing tests::laguna_lap_times -- --ignored --exact --nocapture
COPPER_LAGUNA_FIXED_LINE=1 cargo test --release -p cu-racing --bin cu-racing tests::laguna_lap_times -- --ignored --exact --nocapture
```

Set `COPPER_LAGUNA_RECORD='revision and what changed'` on either command
to append a completed benchmark here. Leave it unset for a scratch run.
Record incomplete runs in the history with the reason. Twin's **Best**
is session-local. The rolling `logs/racer.copper` holds the latest
interactive recording for diagnosis.

## Benchmark ledger

| Change or revision | Line mode | First race (s) | Flying (s) | Flying sectors (s) | Rail contacts | Line updates | Max final line difference (m) |
|---|---|---:|---:|---:|---:|---:|---:|
| 65f93df6c4b fixed-line comparison | fixed optimized | 33.897 | 32.699 | 18.938 / 3.607 / 10.153 | 0 | 0 | 0.000 |
| 65f93df6c4b current anytime, run 1 | anytime | 34.677 | 33.183 | 19.310 / 3.518 / 10.355 | 1 | 3 | 0.264 |
| 65f93df6c4b current anytime, run 2 | anytime | 35.550 | 33.438 | 19.456 / 3.444 / 10.538 | 0 | 3 | 0.264 |
| 65f93df6c4b fixed-line repeat | fixed optimized | 33.897 | 32.699 | 18.938 / 3.607 / 10.153 | 0 | 0 | 0.000 |
| 65f93df6c4b distance trace, run 1 | anytime | 34.477 | 33.387 | 19.245 / 3.562 / 10.580 | 0 | 3 | 0.264 |
| 65f93df6c4b distance trace, run 1 line held fixed | fixed captured anytime line | 34.618 | 33.999 | 19.349 / 3.863 / 10.786 | 0 | 0 | 0.264 |
| 65f93df6c4b distance trace, run 2 | anytime | 35.155 | 33.200 | 19.237 / 3.561 / 10.401 | 0 | 3 | 0.264 |
