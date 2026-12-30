//! Rebuild the embedded skidpad response table using the interactive Avian plant.
mod calibration;
pub mod car;
pub mod drivetrain;
pub mod grip;
pub mod shell;
mod tires;

use avian3d::prelude::*;
use bevy::prelude::*;
use bevy::time::TimeUpdateStrategy;
use calibration::{Maneuver, Response, Skidpad};
use car::{Car, Controls, HZ, START, chassis, simulation};
use clap::Parser;
use cu_lut::Row;
use cu29::units::Quantity;
use cu29::units::si::f32::{Angle, Force, Ratio};
use cu29::units::si::{angle::degree, force::newton, ratio::ratio};
use std::path::PathBuf;
use std::time::Duration;

#[derive(Parser)]
#[command(about = "Sample dry skidpad responses and validate interpolation against the plant")]
struct Args {
    /// Write a separate campaign here instead of replacing the embedded assets.
    #[arg(long, default_value = concat!(env!("CARGO_MANIFEST_DIR"), "/assets"))]
    output_dir: PathBuf,
    /// Regenerate in memory and fail on stale assets without writing.
    #[arg(long, conflicts_with = "history")]
    check: bool,
    /// Compare two-command trials with different retained states, without writing assets.
    #[arg(long)]
    history: bool,
    /// Compare open-loop hybrid predictions with uninterrupted skidpad runs.
    #[arg(long, conflicts_with_all = ["history","check"])]
    rollout: bool,
}

const TICKS: usize = 25;
const COUNTS: [u32; 5] = [6, 9, 5, 5, 5];

fn envelope() -> (Maneuver, Maneuver) {
    use cu29::units::si::f32::{AngularVelocity as Rate, Velocity};
    use cu29::units::si::{angular_velocity::radian_per_second, velocity::meter_per_second};
    let limit = |speed, sign| {
        (
            Velocity::new::<meter_per_second>(speed),
            Angle::new::<degree>(35. * sign),
            Rate::new::<radian_per_second>(4. * sign),
            Ratio::new::<ratio>(sign),
            Ratio::new::<ratio>(sign),
        )
    };
    (limit(1., -1.), limit(16., 1.))
}

struct Pad {
    app: App,
    id: Entity,
    rest: Vec3,
}

impl Pad {
    fn new() -> Self {
        let mut app = App::new();
        app.add_plugins((MinimalPlugins, TransformPlugin, simulation))
            .insert_resource(TimeUpdateStrategy::ManualDuration(Duration::from_secs_f64(
                1. / HZ,
            )));
        app.finish();
        app.cleanup();
        app.world_mut().spawn((
            RigidBody::Static,
            Collider::cuboid(200., 1., 200.),
            Transform::from_xyz(0., -0.5, 0.),
        ));
        let id = app.world_mut().spawn(chassis()).id();
        for _ in 0..250 {
            app.update();
        }
        let rest = app.world().get::<Position>(id).unwrap().0;
        assert!((rest.y - START.y).abs() < 0.002, "unsettled skidpad");
        Self { app, id, rest }
    }

    fn measure(&mut self, [speed, slip, rate, steer, pedal]: [f32; 5]) -> [f32; 13] {
        self.restart([speed, slip, rate, steer, pedal], None, 0.)
    }

    fn restart(
        &mut self,
        [speed, slip, rate, steer, pedal]: [f32; 5],
        motor: Option<drivetrain::Drivetrain>,
        steering: f32,
    ) -> [f32; 13] {
        let (sin, cos) = slip.sin_cos();
        let velocity = Vec3::new(-speed * sin, 0., -speed * cos);
        let mut car = Car::default();
        // Equal free rolling tread speeds along the initial body axis.
        car.motor.speed = -velocity.z;
        if let Some(motor) = motor {
            car.motor = motor;
        }
        car.steering = steering;
        self.app.insert_resource(Controls { steer, pedal });
        self.app.world_mut().entity_mut(self.id).insert((
            car,
            Transform::from_translation(self.rest),
            Position(self.rest),
            Rotation::default(),
            LinearVelocity(velocity),
            AngularVelocity(Vec3::Y * rate),
        ));
        for _ in 0..TICKS {
            self.app.update();
        }
        let body = self.app.world().entity(self.id);
        let delta = body.get::<Position>().unwrap().0 - self.rest;
        let q = body.get::<Rotation>().unwrap().0;
        let nose = q * Vec3::NEG_Z;
        let v = body.get::<LinearVelocity>().unwrap().0;
        let local = q.inverse() * v;
        let yaw_rate = body.get::<AngularVelocity>().unwrap().y;
        let dt = TICKS as f32 / HZ as f32;
        let a = (v - velocity) / dt;
        let [fl, fr, rl, rr] = body.get::<Car>().unwrap().motor.wheel_speeds();
        [
            -delta.z,
            -delta.x,
            (-nose.x).atan2(-nose.z),
            -local.z,
            -local.x,
            yaw_rate,
            -a.z,
            -a.x,
            (yaw_rate - rate) / dt,
            fl,
            fr,
            rl,
            rr,
        ]
    }
}

#[path = "build_lut/history.rs"]
mod history;
#[path = "build_lut/predictor.rs"]
mod predictor;
#[path = "build_lut/rollout.rs"]
mod rollout;

fn tire_tables() -> Result<[Vec<u8>; 2], &'static str> {
    Ok([
        tires::Gain::encode(
            [Force::default()],
            [Force::new::<newton>(40.)],
            [161],
            |[load]| {
                [true, false].map(|front| {
                    tires::CorneringGain::from_coherent(drivetrain::cornering_gain(
                        front,
                        load.raw(),
                    ))
                })
            },
        )?,
        tires::Traction::encode(
            [Ratio::default()],
            [Ratio::new::<ratio>(2.5)],
            [251],
            |[demand]| [Ratio::new::<ratio>(drivetrain::traction(demand.raw()))],
        )?,
    ])
}

fn halton(mut n: usize, base: usize) -> f32 {
    let mut weight = 1.;
    let mut t = 0.;
    while n > 0 {
        weight /= base as f32;
        t += weight * (n % base) as f32;
        n /= base;
    }
    t
}

fn main() -> Result<(), Box<dyn std::error::Error>> {
    let args = Args::parse();
    let mut pad = Pad::new();
    if args.rollout {
        return rollout::run(&mut pad, &args.output_dir);
    }
    if args.history {
        return history::run(&mut pad, &args.output_dir);
    }
    let probe = [7., 0., 0., 0., 1.];
    let initial = pad.measure(probe);
    assert!(initial[6] > 0. && pad.measure([7., 0., 0., 0., -1.])[6] < 0.);
    let nodes: u32 = COUNTS.iter().product();
    println!("Sampling {nodes} skidpad responses at {HZ} Hz over {TICKS} ticks each");
    let (min, max) = envelope();
    let raw = Skidpad::encode(min, max, COUNTS, |point| {
        Response::from_coherent(pad.measure(point.coherent()))
    })?;
    let (min, max) = (min.coherent(), max.coherent());
    assert_eq!(
        initial,
        pad.measure(probe),
        "trial state leaked between samples"
    );
    let table = Skidpad::from_bytes(&raw)?;
    // Independent trials inside cells using a deterministic Halton sequence.
    let mut squares = [0f64; 13];
    const CHECKS: usize = 256;
    for sample in 1..=CHECKS {
        let point = std::array::from_fn(|i| {
            let base = [2, 3, 5, 7, 11][i];
            let t = halton(sample, base);
            min[i] + t * (max[i] - min[i])
        });
        let mut predicted = Response::from_coherent([0.; 13]);
        assert!(table.sample(&Maneuver::from_coherent(point), &mut predicted));
        let predicted = predicted.coherent();
        let actual = pad.measure(point);
        for i in 0..13 {
            let error = f64::from(predicted[i] - actual[i]);
            assert!(error.is_finite());
            squares[i] += error * error;
        }
    }
    let rms = squares.map(|s| (s / CHECKS as f64).sqrt());
    let [gain, traction] = tire_tables()?;
    let report = serde_json::json!({
        "blake3": blake3::hash(&raw).to_hex().as_str(),
        "tires": {
          "gain.lut": {"input":"load_N","outputs":["front_gain_per_rad","rear_gain_per_rad"],"blake3":blake3::hash(&gain).to_hex().as_str()},
          "traction.lut":{"input":"combined_demand","outputs":["force_over_mu_load"],"blake3":blake3::hash(&traction).to_hex().as_str()}
        },
        "plant": "Avian, dry flat asphalt, default chassis, shell and differential, settled ride height, neutral steering and current, tread speed = initial forward speed",
        "parameters": {
            "mass_kg": car::MASS, "front_to_cg_m": car::LF, "rear_to_cg_m": car::LR,
            "track_m": 2. * car::HALF_TRACK, "ride_height_m": car::HEIGHT,
            "dry_mu": car::MU, "spring_n_m": car::SPRING, "damping_ns_m": car::DAMPING,
            "rear_toe_rad": car::Alignment::default().rear_toe,
            "wheel_radius_m": drivetrain::RADIUS,
        },
        "hz": HZ, "ticks": TICKS,
        "inputs": ["speed_m_s","sideslip_rad","yaw_rate_rad_s","steer_normalized","pedal_normalized"],
        "axes_min_max_count": std::array::from_fn::<_,5,_>(|i| (min[i],max[i],COUNTS[i])),
        "outputs": ["forward_m","left_m","yaw_rad","body_forward_m_s","body_left_m_s","yaw_rate_rad_s","mean_forward_m_s2","mean_left_m_s2","mean_yaw_rad_s2","fl_m_s","fr_m_s","rl_m_s","rr_m_s"],
        "validation_samples": CHECKS,"validation_rms": rms,
    });
    let metadata = serde_json::to_string_pretty(&report)? + "\n";
    if !args.check {
        std::fs::create_dir_all(&args.output_dir)?;
    }
    for (name, bytes) in [
        ("gain.lut", gain.as_slice()),
        ("traction.lut", traction.as_slice()),
        ("skidpad.lut", raw.as_slice()),
        ("skidpad.json", metadata.as_bytes()),
    ] {
        let path = args.output_dir.join(name);
        if args.check {
            if std::fs::read(&path)? != bytes {
                return Err(format!("Stale table asset {}", path.display()).into());
            }
        } else {
            std::fs::write(&path, bytes)?;
        }
        println!("{} ({} bytes)", path.display(), bytes.len());
    }
    println!(
        "100 ms RMS error: position {:.4} m, yaw {:.4} rad, forward speed {:.4} m/s",
        rms[0].hypot(rms[1]),
        rms[2],
        rms[3]
    );
    Ok(())
}
