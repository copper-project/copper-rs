//! Right-multiplicative error state in local ENU. Error coordinates are
//! position, velocity, body rotation, accelerometer bias and gyro bias.
use super::*;
use nalgebra::{Matrix3, SMatrix, SVector, UnitQuaternion};

type Covariance = SMatrix<f64, 15, 15>;
type Mat3 = Matrix3<f64>;
const G: f64 = 9.80665;

#[derive(Clone)]
pub(crate) struct Filter {
    pub time: CuTime,
    pub position: Vec3,
    pub velocity: Vec3,
    pub attitude: UnitQuaternion<f64>,
    accel_bias: Vec3,
    gyro_bias: Vec3,
    pub covariance: Covariance,
}

impl Filter {
    pub fn new(yaw: f64) -> Self {
        let mut covariance = Covariance::zeros();
        // Initial standard deviations, assuming a surveyed, level start.
        for (i, std) in [
            1., 1., 1., 1., 1., 1., 0.03, 0.03, 0.05, 0.2, 0.2, 0.2, 0.02, 0.02, 0.02,
        ]
        .into_iter()
        .enumerate()
        {
            covariance[(i, i)] = std * std;
        }
        Self {
            time: CuTime::default(),
            position: Vec3::zeros(),
            velocity: Vec3::zeros(),
            attitude: UnitQuaternion::from_euler_angles(0., 0., yaw),
            accel_bias: Vec3::zeros(),
            gyro_bias: Vec3::zeros(),
            covariance,
        }
    }

    pub fn stationary_bias(&mut self, bias: Vec3) {
        self.gyro_bias = bias;
        // Two-second mean with provisional 0.01 rad/sqrt(s) noise density.
        for i in 12..15 {
            self.covariance[(i, i)] = 0.0001 / 2.;
        }
    }

    pub fn propagate(&mut self, sample: &Sample, until: CuTime) {
        let dt = (until - self.time).as_nanos() as f64 * 1e-9;
        self.time = until;
        let rate = Vec3::from(sample.rate) - self.gyro_bias;
        let force = Vec3::from(sample.force) - self.accel_bias;
        let half = UnitQuaternion::from_scaled_axis(rate * (0.5 * dt));
        let rotation = (self.attitude * half).to_rotation_matrix().into_inner();
        let accel = rotation * force - Vec3::z() * G;
        self.position += (self.velocity + accel * (0.5 * dt)) * dt;
        self.velocity += accel * dt;
        self.attitude *= half * half;
        self.attitude.renormalize();

        let mut f = Covariance::identity();
        let step = Mat3::identity() * dt;
        f.fixed_view_mut::<3, 3>(0, 3).copy_from(&step);
        f.fixed_view_mut::<3, 3>(3, 6)
            .copy_from(&(-rotation * force.cross_matrix() * dt));
        f.fixed_view_mut::<3, 3>(3, 9).copy_from(&(-rotation * dt));
        f.fixed_view_mut::<3, 3>(6, 6)
            .copy_from(&(Mat3::identity() - rate.cross_matrix() * dt));
        f.fixed_view_mut::<3, 3>(6, 12).copy_from(&(-step));
        self.covariance = f * self.covariance * f.transpose();
        // Provisional continuous noise variances for acceleration, rotation
        // and the two bias random walks. Calibrate with stationary logs.
        for (block, var) in [0.04, 0.0001, 0.0001, 0.000001].into_iter().enumerate() {
            for axis in 0..3 {
                let i = 3 + 3 * block + axis;
                self.covariance[(i, i)] += dt * var;
            }
        }
    }

    pub fn correct(&mut self, obs: &Observation, arm: Vec3, rate: Vec3, initial: bool) -> bool {
        let r = self.attitude.to_rotation_matrix().into_inner();
        let spin = (rate - self.gyro_bias).cross(&arm);
        let pos = obs.position - r * arm;
        let vel = obs.velocity - r * spin;
        if initial {
            self.position = pos;
            self.velocity = vel;
            for i in 0..6 {
                self.covariance.row_mut(i).fill(0.);
                self.covariance.column_mut(i).fill(0.);
                self.covariance[(i, i)] = obs.variance[i];
            }
            return true;
        }
        let mut residual = SVector::<f64, 6>::zeros();
        residual
            .fixed_rows_mut::<3>(0)
            .copy_from(&(pos - self.position));
        residual
            .fixed_rows_mut::<3>(3)
            .copy_from(&(vel - self.velocity));
        let mut h = SMatrix::<f64, 6, 15>::identity();
        h.fixed_view_mut::<3, 3>(0, 6)
            .copy_from(&(-r * arm.cross_matrix()));
        h.fixed_view_mut::<3, 3>(3, 6)
            .copy_from(&(-r * spin.cross_matrix()));
        h.fixed_view_mut::<3, 3>(3, 12)
            .copy_from(&(r * arm.cross_matrix()));
        let noise = SMatrix::<f64, 6, 6>::from_diagonal(&obs.variance);
        let ph = self.covariance * h.transpose();
        let Some(chol) = (h * ph + noise).cholesky() else {
            return false;
        };
        // Squared Mahalanobis distance across the six observed components.
        if residual.dot(&chol.solve(&residual)) > 25. {
            return false;
        }
        let k = chol.solve(&ph.transpose()).transpose();
        let dx = k * residual;
        self.position += dx.fixed_rows::<3>(0);
        self.velocity += dx.fixed_rows::<3>(3);
        let angle = dx.fixed_rows::<3>(6).into_owned();
        self.attitude *= UnitQuaternion::from_scaled_axis(angle);
        self.accel_bias += dx.fixed_rows::<3>(9);
        self.gyro_bias += dx.fixed_rows::<3>(12);
        let a = Covariance::identity() - k * h;
        let mut reset = Covariance::identity();
        reset
            .fixed_view_mut::<3, 3>(6, 6)
            .copy_from(&(Mat3::identity() - angle.cross_matrix() * 0.5));
        self.covariance = reset
            * (a * self.covariance * a.transpose() + k * noise * k.transpose())
            * reset.transpose();
        true
    }
}

impl Freezable for Filter {
    fn freeze<E: Encoder>(&self, e: &mut E) -> Result<(), EncodeError> {
        Encode::encode(&self.time, e)?;
        for slice in [
            self.position.as_slice(),
            self.velocity.as_slice(),
            self.attitude.coords.as_slice(),
            self.accel_bias.as_slice(),
            self.gyro_bias.as_slice(),
            self.covariance.as_slice(),
        ] {
            for v in slice {
                Encode::encode(v, e)?;
            }
        }
        Ok(())
    }
    fn thaw<D: Decoder>(&mut self, d: &mut D) -> Result<(), DecodeError> {
        self.time = Decode::decode(d)?;
        let mut q = nalgebra::Quaternion::identity();
        for slice in [
            self.position.as_mut_slice(),
            self.velocity.as_mut_slice(),
            q.coords.as_mut_slice(),
            self.accel_bias.as_mut_slice(),
            self.gyro_bias.as_mut_slice(),
            self.covariance.as_mut_slice(),
        ] {
            for v in slice {
                *v = Decode::decode(d)?;
            }
        }
        self.attitude = UnitQuaternion::new_unchecked(q);
        Ok(())
    }
}
