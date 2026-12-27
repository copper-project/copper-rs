#![cfg_attr(not(feature = "std"), no_std)]
//! RTK/inertial navigation in an east, north, up frame.
mod filter;

use bincode::{
    Decode, Encode,
    de::Decoder,
    enc::Encoder,
    error::{DecodeError, EncodeError},
};
use cu_gnss_payloads::{GnssAccuracy, GnssFixSolution, GnssFixType};
use cu_sensor_payloads::ImuPayload;
use cu29::prelude::*;
use cu29::units::si::{
    acceleration::meter_per_second_squared,
    angle::radian,
    angular_velocity::radian_per_second,
    f32::{Angle, Length, Velocity},
    length::meter,
    velocity::meter_per_second,
};
use filter::Filter;
#[cfg(not(feature = "std"))]
use nalgebra::{ComplexField, RealField};
use nalgebra::{SVector, Vector3};
use serde::{Deserialize, Serialize};

type Vec3 = Vector3<f64>;
const CAPACITY: usize = 128;
const MAX_AGE: CuDuration = CuDuration::from_millis(250);

#[derive(Debug, Clone, Default, Serialize, Deserialize, Encode, Decode, Reflect, PartialEq)]
pub struct Navigation {
    pub east: Length,
    pub north: Length,
    pub up: Length,
    pub forward: Velocity,
    pub left: Velocity,
    pub yaw: Angle,
    pub sideslip: Angle,
    pub sideslip_valid: bool,
    pub horizontal_sigma: Length,
    pub yaw_sigma: Angle,
    pub fix_age: CuDuration,
}

#[derive(Default, Copy, Clone, Encode, Decode)]
struct Sample {
    end: CuTime,
    force: [f64; 3],
    rate: [f64; 3],
}

struct Observation {
    position: Vec3,
    velocity: Vec3,
    variance: SVector<f64, 6>,
}

struct Survey {
    lat: f64,
    lon: f64,
    height: f64,
    arm: Vec3,
    east_scale: f64,
    north_scale: f64,
}

impl Survey {
    fn observation(&self, fix: &GnssFixSolution, quality: &GnssAccuracy) -> Option<Observation> {
        if !fix.gnss_fix_ok
            || !fix.differential_solution
            || fix.invalid_llh
            || fix.carrier_solution != 2
            || fix.fix_type != GnssFixType::Fix3D
        {
            return None;
        }
        let h = quality.horizontal.get::<meter>() as f64;
        let v = quality.vertical.get::<meter>() as f64;
        let s = quality.speed.get::<meter_per_second>() as f64;
        if !(h > 0. && h <= 0.1 && v > 0. && v <= 0.25 && s > 0. && s <= 0.5) {
            return None;
        }
        let lat = fix.position.latitude_degrees();
        let lon = fix.position.longitude_degrees();
        let position = Vec3::new(
            (lon - self.lon).to_radians() * self.east_scale,
            (lat - self.lat).to_radians() * self.north_scale,
            fix.height_ellipsoid.get::<meter>() as f64 - self.height,
        );
        let velocity = Vec3::new(
            fix.velocity_east.get::<meter_per_second>() as f64,
            fix.velocity_north.get::<meter_per_second>() as f64,
            -(fix.velocity_down.get::<meter_per_second>() as f64),
        );
        if !(position.norm() < 1000. && velocity.norm() < 100.) {
            return None;
        }
        Some(Observation {
            position,
            velocity,
            variance: SVector::<f64, 6>::new(h * h, h * h, v * v, s * s, s * s, s * s),
        })
    }
}

/// Fixed-lag error-state Kalman filter. The IMU is at the body origin,
/// oriented forward, left, up. Start stationary on a surveyed level grid.
#[derive(Reflect)]
#[reflect(from_reflect = false)]
pub struct GnssImu {
    #[reflect(ignore)]
    survey: Survey,
    #[reflect(ignore)]
    state: State,
}

#[derive(Default, Encode, Decode)]
struct Calibration {
    start: Option<CuTime>,
    last: Option<CuTime>,
    sum: [f64; 3],
    samples: u32,
}

struct State {
    calibration: Option<Calibration>,
    // anchor precedes all retained increments. live is the prediction at
    // the most recent IMU sample, reconstructed after a delayed correction.
    anchor: Filter,
    live: Filter,
    history: [Sample; CAPACITY],
    head: usize,
    count: usize,
    started: bool,
    fault: bool,
    last_fix: Option<CuTime>,
    last_rate: [f64; 3],
}

impl State {
    fn push(&mut self, time: CuTime, imu: &ImuPayload) {
        if self.started && time <= self.live.time {
            return;
        }
        let force = [imu.accel_x, imu.accel_y, imu.accel_z]
            .map(|x| x.get::<meter_per_second_squared>() as f64);
        let rate =
            [imu.gyro_x, imu.gyro_y, imu.gyro_z].map(|x| x.get::<radian_per_second>() as f64);
        if !force.iter().all(|x| x.abs() < 500.)
            || !rate.iter().all(|x| x.abs() < 100.)
            || (self.started && time - self.live.time > CuDuration::from_millis(20))
        {
            self.fault = true;
            return;
        }
        if let Some(cal) = &mut self.calibration {
            if cal.last.is_some_and(|last| time <= last) {
                return;
            }
            // The operator must hold the car still on the level starting grid.
            if cal
                .last
                .is_some_and(|last| time - last > CuDuration::from_millis(20))
                || Vec3::from(rate).norm() > 0.08
                || (Vec3::from(force) - Vec3::z() * 9.80665).norm() > 0.6
            {
                self.fault = true;
                return;
            }
            cal.last = Some(time);
            cal.samples += 1;
            for (sum, r) in cal.sum.iter_mut().zip(rate) {
                *sum += r;
            }
            if time - *cal.start.get_or_insert(time) < CuDuration::from_millis(2000) {
                return;
            }
            self.anchor
                .stationary_bias(Vec3::from(cal.sum) / f64::from(cal.samples));
            self.live.clone_from(&self.anchor);
            self.calibration = None;
        }
        if !self.started {
            self.started = true;
            self.anchor.time = time;
            self.live.time = time;
            self.last_rate = rate;
            return;
        }
        let sample = Sample {
            end: time,
            force,
            rate,
        };
        if self.count == CAPACITY {
            self.advance_anchor(self.history[self.head].end);
        }
        self.history[(self.head + self.count) % CAPACITY] = sample;
        self.count += 1;
        self.live.propagate(&sample, time);
    }

    fn advance_anchor(&mut self, until: CuTime) {
        while self.anchor.time < until {
            let sample = &self.history[self.head];
            self.anchor.propagate(sample, until.min(sample.end));
            self.last_rate = sample.rate;
            if until < sample.end {
                break;
            }
            self.head = (self.head + 1) % CAPACITY;
            self.count -= 1;
        }
    }

    fn correct(&mut self, t: CuTime, obs: &Observation, arm: Vec3) {
        if !self.started
            || t < self.anchor.time
            || t > self.live.time
            || self.live.time - t > MAX_AGE
            || self.last_fix.is_some_and(|last| t <= last)
        {
            return;
        }
        self.advance_anchor(t);
        if !self
            .anchor
            .correct(obs, arm, self.last_rate.into(), self.last_fix.is_none())
        {
            return;
        }
        self.last_fix = Some(t);
        self.live.clone_from(&self.anchor);
        for i in 0..self.count {
            let sample = &self.history[(self.head + i) % CAPACITY];
            self.live.propagate(sample, sample.end);
        }
    }

    fn estimate(&self) -> Option<Navigation> {
        let f = &self.live;
        let age = f.time - self.last_fix?;
        if self.fault || age > MAX_AGE {
            return None;
        }
        let body = f.attitude.inverse_transform_vector(&f.velocity);
        let valid = body.x * body.x + body.y * body.y >= 1.;
        let (_, _, yaw) = f.attitude.euler_angles();
        let p = &f.covariance;
        Some(Navigation {
            east: Length::new::<meter>(f.position.x as f32),
            north: Length::new::<meter>(f.position.y as f32),
            up: Length::new::<meter>(f.position.z as f32),
            forward: Velocity::new::<meter_per_second>(body.x as f32),
            left: Velocity::new::<meter_per_second>(body.y as f32),
            yaw: Angle::new::<radian>(yaw as f32),
            sideslip: Angle::new::<radian>(if valid {
                body.y.atan2(body.x) as f32
            } else {
                0.
            }),
            sideslip_valid: valid,
            horizontal_sigma: Length::new::<meter>((p[(0, 0)] + p[(1, 1)]).sqrt() as f32),
            yaw_sigma: Angle::new::<radian>(p[(8, 8)].sqrt() as f32),
            fix_age: age,
        })
    }
}

impl CuTask for GnssImu {
    type Resources<'r> = ();
    type Input<'m> = input_msg!('m, ImuPayload, GnssFixSolution, GnssAccuracy);
    type Output<'m> = output_msg!(Navigation);
    fn new(config: Option<&ComponentConfig>, _: ()) -> CuResult<Self> {
        let cfg = config.ok_or(CuError::from("Survey required"))?;
        let required = |key: &str| -> CuResult<f64> {
            cfg.get::<f64>(key)?
                .filter(|x| x.is_finite())
                .ok_or(CuError::from("Missing or invalid survey value"))
        };
        let lat = required("latitude_deg")?;
        let lon = required("longitude_deg")?;
        let height = required("ellipsoid_m")?;
        let yaw = required("yaw_deg")?;
        let arm = Vec3::new(
            required("antenna_forward_m")?,
            required("antenna_left_m")?,
            required("antenna_up_m")?,
        );
        if lat.abs() > 89.
            || lon.abs() > 180.
            || height.abs() > 10000.
            || yaw.abs() > 360.
            || arm.norm() > 10.
        {
            return Err("Survey out of bounds".into());
        }
        // WGS84 radii of curvature at the fixed survey origin.
        let (sin, cos) = lat.to_radians().sin_cos();
        let e2 = 0.00669437999014;
        let d = 1. - e2 * sin * sin;
        let n = 6378137. / d.sqrt();
        let survey = Survey {
            lat,
            lon,
            height,
            arm,
            east_scale: (n + height) * cos,
            north_scale: n * (1. - e2) / d + height,
        };
        let anchor = Filter::new(yaw.to_radians());
        Ok(Self {
            survey,
            state: State {
                calibration: cfg
                    .get::<bool>("stationary_calibration")?
                    .unwrap_or(false)
                    .then(Calibration::default),
                live: anchor.clone(),
                anchor,
                history: [Sample::default(); CAPACITY],
                head: 0,
                count: 0,
                started: false,
                fault: false,
                last_fix: None,
                last_rate: [0.; 3],
            },
        })
    }
    fn process(
        &mut self,
        ctx: &CuContext,
        input: &Self::Input<'_>,
        output: &mut Self::Output<'_>,
    ) -> CuResult<()> {
        output.clear_payload();
        output.tov = Tov::None;
        let now = ctx.now();
        let (imu, fix, accuracy) = input;
        let state = &mut self.state;
        if state.fault {
            return Ok(());
        }
        if let (Tov::Time(t), Some(payload)) = (imu.tov, imu.payload())
            && t <= now
        {
            state.push(t, payload);
        }
        if state.fault {
            return Ok(());
        }
        if let (Tov::Time(t), Some(fix), Some(acc)) = (fix.tov, fix.payload(), accuracy.payload())
            && t <= now
            && now - t <= MAX_AGE
            && accuracy.tov == Tov::Time(t)
            && let Some(obs) = self.survey.observation(fix, acc)
        {
            state.correct(t, &obs, self.survey.arm);
        }
        if state.started
            && state.live.time <= now
            && state.last_fix.is_some_and(|t| now - t <= MAX_AGE)
            && now - state.live.time <= CuDuration::from_millis(20)
            && let Some(nav) = state.estimate()
        {
            output.tov = Tov::Time(state.live.time);
            output.set_payload(nav);
        }
        Ok(())
    }
}

impl Freezable for GnssImu {
    fn freeze<E: Encoder>(&self, e: &mut E) -> Result<(), EncodeError> {
        let s = &self.state;
        Encode::encode(&s.calibration, e)?;
        s.anchor.freeze(e)?;
        s.live.freeze(e)?;
        Encode::encode(&(s.started, s.fault, s.last_fix, s.last_rate, s.count), e)?;
        for i in 0..s.count {
            Encode::encode(&s.history[(s.head + i) % CAPACITY], e)?;
        }
        Ok(())
    }
    fn thaw<D: Decoder>(&mut self, d: &mut D) -> Result<(), DecodeError> {
        let s = &mut self.state;
        s.calibration = Decode::decode(d)?;
        s.anchor.thaw(d)?;
        s.live.thaw(d)?;
        (s.started, s.fault, s.last_fix, s.last_rate, s.count) = Decode::decode(d)?;
        s.head = 0;
        if s.count > CAPACITY {
            return Err(DecodeError::Other("Invalid inertial history length"));
        }
        for sample in &mut s.history[..s.count] {
            *sample = Decode::decode(d)?;
        }
        Ok(())
    }
}

#[cfg(test)]
mod tests;
