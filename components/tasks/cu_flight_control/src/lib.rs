//! Attitude and body-rate control followed by per-motor Quad X mixing.
#![cfg_attr(not(feature = "std"), no_std)]

extern crate cu29 as bevy;

pub use cu_ahrs::AhrsPose;
pub use cu_bdshot::EscCommand;
use cu_pid::{PIDControlOutputPayload, PIDController};
pub use cu_sensor_payloads::ImuPayload;
use cu29::bincode::{Decode, Encode};
use cu29::prelude::*;
use cu29::units::si::angle::radian;
use cu29::units::si::angular_velocity::radian_per_second;
use cu29::units::si::f32::{AngularVelocity, Ratio};
use cu29::units::si::ratio::ratio;
use serde::{Deserialize, Serialize};

mod gyro_derivative;
use gyro_derivative::GyroDerivative;

/// How the attitude controller interprets roll and pitch inputs.
#[derive(
    Debug, Default, Clone, Copy, Encode, Decode, Serialize, Deserialize, PartialEq, Eq, Reflect,
)]
#[repr(u8)]
pub enum FlightMode {
    #[default]
    Angle = 0,
    Acro = 1,
    PositionHold = 2,
}

/// Normalized stick and throttle inputs with arming and mode flags.
#[derive(Debug, Default, Clone, Copy, Encode, Decode, Serialize, Deserialize, Reflect)]
pub struct ControlInputs {
    pub roll: Ratio,
    pub pitch: Ratio,
    pub yaw: Ratio,
    pub throttle: Ratio,
    pub armed: bool,
    pub mode: FlightMode,
    pub auto: bool,
}

/// Requested angular velocity around each body axis.
#[derive(Debug, Default, Clone, Encode, Decode, Serialize, Deserialize, Reflect)]
pub struct BodyRateSetpoint {
    pub roll: AngularVelocity,
    pub pitch: AngularVelocity,
    pub yaw: AngularVelocity,
}

/// Normalized roll, pitch and yaw corrections for the mixer.
#[derive(Debug, Default, Clone, Encode, Decode, Serialize, Deserialize, Reflect)]
pub struct BodyCommand {
    pub roll: Ratio,
    pub pitch: Ratio,
    pub yaw: Ratio,
}

impl Freezable for FlightMode {}
impl Freezable for ControlInputs {}
impl Freezable for BodyRateSetpoint {}
impl Freezable for BodyCommand {}

macro_rules! debug_rl {
    ($now:expr, { $($body:tt)* }) => {{
        #[cfg(any(feature = "std", feature = "textlogs"))]
        {
            // Each call site has its own log cadence.
            static LAST: spin::Mutex<OptionCuTime> = spin::Mutex::new(OptionCuTime::none());
            let mut last = LAST.lock();
            if last.is_none() || $now - last.unwrap() >= CuDuration::from_millis(500) {
                *last = $now.into();
                $($body)*
            }
        }
    }};
}

macro_rules! host_status {
    ($metadata:expr, $status:expr) => {{
        #[cfg(feature = "std")]
        {
            $metadata.set_status($status);
        }
    }};
}

struct AxisPid {
    pid: PIDController,
    initialized: bool,
}

impl AxisPid {
    fn new(pid: PIDController) -> Self {
        Self {
            pid,
            initialized: false,
        }
    }

    fn reset(&mut self) {
        self.pid.reset();
        self.initialized = false;
    }

    fn reset_integral(&mut self) {
        self.pid.reset_integral();
    }

    fn update(&mut self, measurement: f32, dt: CuDuration) -> Option<PIDControlOutputPayload> {
        // cu_pid expects dt in microseconds (it divides by 1e6), so scale nanoseconds down.
        let dt_pid = CuDuration::from_nanos((dt.as_nanos() / 1_000).max(1));
        if !self.initialized {
            self.pid.init_measurement(measurement);
            self.initialized = true;
            return None;
        }
        Some(self.pid.next_control_output(measurement, dt_pid))
    }
}

impl Freezable for AxisPid {
    fn freeze<E: cu29::bincode::enc::Encoder>(
        &self,
        encoder: &mut E,
    ) -> Result<(), cu29::bincode::error::EncodeError> {
        self.pid.freeze(encoder)?;
        Encode::encode(&self.initialized, encoder)?;
        Ok(())
    }

    fn thaw<D: cu29::bincode::de::Decoder>(
        &mut self,
        decoder: &mut D,
    ) -> Result<(), cu29::bincode::error::DecodeError> {
        self.pid.thaw(decoder)?;
        self.initialized = Decode::decode(decoder)?;
        Ok(())
    }
}

/// Converts attitude and control inputs into body-rate setpoints.
#[derive(Reflect)]
#[reflect(from_reflect = false)]
pub struct AttitudeController {
    #[reflect(ignore)]
    roll_pid: AxisPid,
    #[reflect(ignore)]
    pitch_pid: AxisPid,
    angle_limit_rad: f32,
    rate_limit_rad: f32,
    acro_rate_rad: f32,
    acro_expo: f32,
    dt_fallback: CuDuration,
    last_time: Option<CuTime>,
    #[reflect(ignore)]
    last_mode: FlightMode,
}

impl Freezable for AttitudeController {
    fn freeze<E: cu29::bincode::enc::Encoder>(
        &self,
        encoder: &mut E,
    ) -> Result<(), cu29::bincode::error::EncodeError> {
        self.roll_pid.freeze(encoder)?;
        self.pitch_pid.freeze(encoder)?;
        Encode::encode(&self.last_time, encoder)?;
        Encode::encode(&self.last_mode, encoder)?;
        Ok(())
    }

    fn thaw<D: cu29::bincode::de::Decoder>(
        &mut self,
        decoder: &mut D,
    ) -> Result<(), cu29::bincode::error::DecodeError> {
        self.roll_pid.thaw(decoder)?;
        self.pitch_pid.thaw(decoder)?;
        self.last_time = Decode::decode(decoder)?;
        self.last_mode = Decode::decode(decoder)?;
        Ok(())
    }
}

impl CuTask for AttitudeController {
    type Input<'m> = input_msg!('m, AhrsPose, ControlInputs);
    type Output<'m> = CuMsg<BodyRateSetpoint>;
    type Resources<'r> = ();

    fn new(config: Option<&ComponentConfig>, _resources: Self::Resources<'_>) -> CuResult<Self>
    where
        Self: Sized,
    {
        let angle_limit_rad = cfg_f32(config, "angle_limit_deg", 25.0)?.to_radians();
        let rate_limit_rad = cfg_f32(config, "rate_limit_dps", 180.0)?.to_radians();
        let acro_rate_rad = cfg_f32(config, "acro_rate_dps", 360.0)?.to_radians();
        let acro_expo = normalize_expo(cfg_f32(config, "acro_expo", 0.0)?);
        let kp = cfg_f32(config, "kp", 4.0)?;
        let ki = cfg_f32(config, "ki", 0.0)?;
        let kd = cfg_f32(config, "kd", 0.0)?;
        let dt_fallback = CuDuration::from_millis(cfg_u32(config, "dt_ms", 10)? as u64);

        let roll_pid = PIDController::new(
            kp,
            ki,
            kd,
            0.0,
            rate_limit_rad,
            rate_limit_rad,
            rate_limit_rad,
            rate_limit_rad,
            CuDuration::default(),
        );
        let pitch_pid = PIDController::new(
            kp,
            ki,
            kd,
            0.0,
            rate_limit_rad,
            rate_limit_rad,
            rate_limit_rad,
            rate_limit_rad,
            CuDuration::default(),
        );

        Ok(Self {
            roll_pid: AxisPid::new(roll_pid),
            pitch_pid: AxisPid::new(pitch_pid),
            angle_limit_rad,
            rate_limit_rad,
            acro_rate_rad,
            acro_expo,
            dt_fallback,
            last_time: None,
            last_mode: FlightMode::Angle,
        })
    }

    fn process<'i, 'o>(
        &mut self,
        ctx: &CuContext,
        input: &Self::Input<'i>,
        output: &mut Self::Output<'o>,
    ) -> CuResult<()> {
        let (pose_msg, ctrl_msg) = *input;
        let pose_tov = expect_tov_time(pose_msg.tov)?;
        let _ = expect_tov_time(ctrl_msg.tov)?;
        let output_tov = Tov::Time(pose_tov);
        let Some(pose) = pose_msg.payload() else {
            output.tov = output_tov;
            host_status!(output.metadata, "att no-pose");
            output.clear_payload();
            return Ok(());
        };
        let Some(ctrl) = ctrl_msg.payload() else {
            output.tov = output_tov;
            host_status!(output.metadata, "att no-ctrl");
            output.clear_payload();
            return Ok(());
        };

        if !ctrl.armed {
            self.roll_pid.reset();
            self.pitch_pid.reset();
            self.last_mode = ctrl.mode;
            output.tov = output_tov;
            host_status!(output.metadata, "disarm");
            output.set_payload(BodyRateSetpoint::default());
            return Ok(());
        }

        if ctrl.mode != self.last_mode {
            self.roll_pid.reset();
            self.pitch_pid.reset();
            self.last_mode = ctrl.mode;
        }

        let now = ctx.now();
        let dt = dt_or_fallback(&mut self.last_time, now, self.dt_fallback);

        let (roll_rate, pitch_rate) =
            if matches!(ctrl.mode, FlightMode::Angle | FlightMode::PositionHold) {
                let target_roll = (ctrl.roll.get::<ratio>() * self.angle_limit_rad)
                    .clamp(-self.angle_limit_rad, self.angle_limit_rad);
                let target_pitch = (ctrl.pitch.get::<ratio>() * self.angle_limit_rad)
                    .clamp(-self.angle_limit_rad, self.angle_limit_rad);
                let roll_measure = pose.roll.get::<radian>() - target_roll;
                let pitch_measure = pose.pitch.get::<radian>() - target_pitch;
                let roll_out = self.roll_pid.update(roll_measure, dt).unwrap_or_default();
                let pitch_out = self.pitch_pid.update(pitch_measure, dt).unwrap_or_default();
                let roll_rate = roll_out.output;
                let pitch_rate = pitch_out.output;
                (
                    roll_rate.clamp(-self.rate_limit_rad, self.rate_limit_rad),
                    pitch_rate.clamp(-self.rate_limit_rad, self.rate_limit_rad),
                )
            } else {
                self.roll_pid.reset();
                self.pitch_pid.reset();
                let roll_cmd = apply_expo(ctrl.roll.get::<ratio>(), self.acro_expo);
                let pitch_cmd = apply_expo(ctrl.pitch.get::<ratio>(), self.acro_expo);
                (
                    (roll_cmd * self.acro_rate_rad).clamp(-self.acro_rate_rad, self.acro_rate_rad),
                    (pitch_cmd * self.acro_rate_rad).clamp(-self.acro_rate_rad, self.acro_rate_rad),
                )
            };

        let yaw_cmd = apply_expo(ctrl.yaw.get::<ratio>(), self.acro_expo);
        let yaw_rate =
            (yaw_cmd * self.acro_rate_rad).clamp(-self.acro_rate_rad, self.acro_rate_rad);

        output.tov = output_tov;
        host_status!(
            output.metadata,
            format!(
                "{} r{} p{} y{}",
                mode_tag(ctrl.mode),
                roll_rate.to_degrees().round() as i16,
                pitch_rate.to_degrees().round() as i16,
                yaw_rate.to_degrees().round() as i16
            )
        );
        output.set_payload(BodyRateSetpoint {
            roll: AngularVelocity::new::<radian_per_second>(roll_rate),
            pitch: AngularVelocity::new::<radian_per_second>(pitch_rate),
            yaw: AngularVelocity::new::<radian_per_second>(yaw_rate),
        });
        Ok(())
    }
}

/// Tracks body-rate setpoints using measured IMU angular velocity.
#[derive(Reflect)]
#[reflect(from_reflect = false)]
pub struct RateController {
    #[reflect(ignore)]
    roll_pid: AxisPid,
    #[reflect(ignore)]
    pitch_pid: AxisPid,
    #[reflect(ignore)]
    yaw_pid: AxisPid,
    #[reflect(ignore)]
    gyro_d: Option<GyroDerivative>,
    output_limit: f32,
    dt_fallback: CuDuration,
    i_throttle_min: f32,
    airmode_enabled: bool,
    airmode_start_throttle: f32,
    airmode_active: bool,
    last_time: Option<CuTime>,
}

impl Freezable for RateController {
    fn freeze<E: cu29::bincode::enc::Encoder>(
        &self,
        encoder: &mut E,
    ) -> Result<(), cu29::bincode::error::EncodeError> {
        self.roll_pid.freeze(encoder)?;
        self.pitch_pid.freeze(encoder)?;
        self.yaw_pid.freeze(encoder)?;
        Encode::encode(&self.airmode_active, encoder)?;
        Encode::encode(&self.last_time, encoder)?;
        if let Some(filter) = &self.gyro_d {
            Encode::encode(&filter.previous, encoder)?;
            Encode::encode(&filter.output, encoder)?;
        }
        Ok(())
    }

    fn thaw<D: cu29::bincode::de::Decoder>(
        &mut self,
        decoder: &mut D,
    ) -> Result<(), cu29::bincode::error::DecodeError> {
        self.roll_pid.thaw(decoder)?;
        self.pitch_pid.thaw(decoder)?;
        self.yaw_pid.thaw(decoder)?;
        self.airmode_active = Decode::decode(decoder)?;
        self.last_time = Decode::decode(decoder)?;
        if let Some(filter) = &mut self.gyro_d {
            filter.previous = Decode::decode(decoder)?;
            filter.output = Decode::decode(decoder)?;
        }
        Ok(())
    }
}

impl CuTask for RateController {
    type Input<'m> = input_msg!('m, BodyRateSetpoint, ImuPayload, ControlInputs);
    type Output<'m> = CuMsg<BodyCommand>;
    type Resources<'r> = ();

    fn new(config: Option<&ComponentConfig>, _resources: Self::Resources<'_>) -> CuResult<Self>
    where
        Self: Sized,
    {
        let kp = cfg_f32(config, "kp", 0.15)?;
        let ki = cfg_f32(config, "ki", 0.0)?;
        let kd = cfg_f32(config, "kd", 0.0)?;
        let kp_yaw = cfg_f32(config, "kp_yaw", kp)?;
        let ki_yaw = cfg_f32(config, "ki_yaw", ki)?;
        let kd_yaw = cfg_f32(config, "kd_yaw", kd)?;
        let output_limit = cfg_f32(config, "output_limit", 1.0)?;
        let dt_fallback = CuDuration::from_millis(cfg_u32(config, "dt_ms", 10)? as u64);
        let i_throttle_min = cfg_f32(config, "i_throttle_min", 0.05)?;
        let airmode_enabled = cfg_bool(config, "airmode", false)?;
        let airmode_start_throttle =
            normalize_percent(cfg_f32(config, "airmode_start_throttle_percent", 25.0)?);

        let cutoff = cfg_f32(config, "dterm_lowpass_hz", 0.0)?;
        if !cutoff.is_finite() || cutoff < 0.0 {
            return Err(CuError::from(
                "dterm_lowpass_hz must be finite and nonnegative",
            ));
        }
        let gyro_d = (cutoff > 0.0).then(|| GyroDerivative::new(cutoff, kd));
        let error_kd = if gyro_d.is_some() { 0.0 } else { kd };
        let pid = |p: f32, i: f32, d: f32| {
            PIDController::new(
                p,
                i,
                d,
                0.0,
                output_limit,
                output_limit,
                output_limit,
                output_limit,
                CuDuration::default(),
            )
        };

        Ok(Self {
            roll_pid: AxisPid::new(pid(kp, ki, error_kd)),
            pitch_pid: AxisPid::new(pid(kp, ki, error_kd)),
            yaw_pid: AxisPid::new(pid(kp_yaw, ki_yaw, kd_yaw)),
            gyro_d,
            output_limit,
            dt_fallback,
            i_throttle_min,
            airmode_enabled,
            airmode_start_throttle,
            airmode_active: false,
            last_time: None,
        })
    }

    fn process<'i, 'o>(
        &mut self,
        ctx: &CuContext,
        input: &Self::Input<'i>,
        output: &mut Self::Output<'o>,
    ) -> CuResult<()> {
        let (setpoint_msg, imu_msg, ctrl_msg) = *input;
        let _ = expect_tov_time(setpoint_msg.tov)?;
        let imu_tov = expect_tov_time(imu_msg.tov)?;
        let _ctrl_tov = expect_tov_time(ctrl_msg.tov)?;
        let output_tov = Tov::Time(imu_tov);
        if (!ctrl_msg.payload().is_some_and(|ctrl| ctrl.armed)
            || imu_msg.payload().is_none()
            || setpoint_msg.payload().is_none())
            && let Some(filter) = &mut self.gyro_d
        {
            filter.previous = None;
            filter.output = [0.0; 2];
        }
        let Some(setpoint) = setpoint_msg.payload() else {
            output.tov = output_tov;
            host_status!(output.metadata, "rate no-sp");
            output.clear_payload();
            return Ok(());
        };
        let Some(imu) = imu_msg.payload() else {
            output.tov = output_tov;
            host_status!(output.metadata, "rate no-imu");
            output.clear_payload();
            return Ok(());
        };
        let ctrl = ctrl_msg.payload();
        let armed = ctrl.map(|c| c.armed).unwrap_or(false);
        let throttle = ctrl.map(|c| c.throttle.get::<ratio>()).unwrap_or(0.0);

        if !armed {
            self.roll_pid.reset();
            self.pitch_pid.reset();
            self.yaw_pid.reset();
            self.airmode_active = false;
            output.tov = output_tov;
            host_status!(output.metadata, "disarm");
            output.set_payload(BodyCommand::default());
            return Ok(());
        }

        // Latch airmode active once throttle is raised (betaflight behavior)
        if self.airmode_enabled && throttle >= self.airmode_start_throttle {
            self.airmode_active = true;
        } else if !self.airmode_enabled {
            self.airmode_active = false;
        }
        // Note: airmode_active stays true once activated until disarm

        let now = ctx.now();
        let dt = dt_or_fallback(&mut self.last_time, now, self.dt_fallback);

        if self.airmode_enabled && !self.airmode_active {
            self.roll_pid.reset();
            self.pitch_pid.reset();
            self.yaw_pid.reset();
            output.tov = output_tov;
            host_status!(
                output.metadata,
                format!("air wait t{}%", throttle_percent(throttle))
            );
            output.set_payload(BodyCommand::default());
            return Ok(());
        }

        let roll_measure = imu.gyro_x.value - setpoint.roll.get::<radian_per_second>();
        let pitch_measure = imu.gyro_y.value - setpoint.pitch.get::<radian_per_second>();
        let yaw_measure = imu.gyro_z.value - setpoint.yaw.get::<radian_per_second>();

        let mut roll_out = self.roll_pid.update(roll_measure, dt).unwrap_or_default();
        let mut pitch_out = self.pitch_pid.update(pitch_measure, dt).unwrap_or_default();
        let yaw_out = self.yaw_pid.update(yaw_measure, dt).unwrap_or_default();
        if let Some(filter) = &mut self.gyro_d {
            let damping = filter.update(imu_tov.as_nanos(), [imu.gyro_x.value, imu.gyro_y.value]);
            for (axis, d) in [&mut roll_out, &mut pitch_out].into_iter().zip(damping) {
                axis.d = d.clamp(-self.output_limit, self.output_limit);
                axis.output =
                    (axis.p + axis.i + axis.d).clamp(-self.output_limit, self.output_limit);
            }
        }
        let roll_cmd = roll_out.output;
        let pitch_cmd = pitch_out.output;
        let yaw_cmd = yaw_out.output;

        debug_rl!(_ctrl_tov, {
            let sp_roll = setpoint.roll.get::<radian_per_second>().to_degrees();
            let sp_pitch = setpoint.pitch.get::<radian_per_second>().to_degrees();
            let sp_yaw = setpoint.yaw.get::<radian_per_second>().to_degrees();
            let gyro_roll = imu.gyro_x.value.to_degrees();
            let gyro_pitch = imu.gyro_y.value.to_degrees();
            let gyro_yaw = imu.gyro_z.value.to_degrees();
            info!(
                "rate_pid dt_us={} sp_r={} gyro_r={} out_r={} p_r={} i_r={} d_r={}",
                dt.as_micros(),
                sp_roll,
                gyro_roll,
                roll_out.output,
                roll_out.p,
                roll_out.i,
                roll_out.d
            );
            info!(
                "rate_pid sp_p={} gyro_p={} out_p={} p_p={} i_p={} d_p={}",
                sp_pitch, gyro_pitch, pitch_out.output, pitch_out.p, pitch_out.i, pitch_out.d
            );
            info!(
                "rate_pid sp_y={} gyro_y={} out_y={} p_y={} i_y={} d_y={}",
                sp_yaw, gyro_yaw, yaw_out.output, yaw_out.p, yaw_out.i, yaw_out.d
            );
        });

        if throttle < self.i_throttle_min && !self.airmode_active {
            self.roll_pid.reset_integral();
            self.pitch_pid.reset_integral();
            self.yaw_pid.reset_integral();
        }

        output.tov = output_tov;
        host_status!(
            output.metadata,
            format!(
                "t{} r{} p{} y{}",
                throttle_percent(throttle),
                (roll_cmd * 100.0).round() as i16,
                (pitch_cmd * 100.0).round() as i16,
                (yaw_cmd * 100.0).round() as i16
            )
        );
        output.set_payload(BodyCommand {
            roll: Ratio::new::<ratio>(roll_cmd.clamp(-self.output_limit, self.output_limit)),
            pitch: Ratio::new::<ratio>(pitch_cmd.clamp(-self.output_limit, self.output_limit)),
            yaw: Ratio::new::<ratio>(yaw_cmd.clamp(-self.output_limit, self.output_limit)),
        });
        Ok(())
    }
}

const QUADX_MIX: [(f32, f32, f32); 4] = [
    (-1.0, -1.0, -1.0), // rear right
    (-1.0, 1.0, 1.0),   // front right
    (1.0, -1.0, 1.0),   // rear left
    (1.0, 1.0, -1.0),   // front left
];
const DSHOT_MIN_ARM_CMD: u16 = 100;

#[cfg(any(feature = "std", feature = "textlogs"))]
static MOTOR_LOG: spin::Mutex<[u16; 4]> = spin::Mutex::new([0; 4]);

/// Produces one ESC command per instance, selected by `motor_index`.
#[derive(Reflect)]
pub struct QuadXMixer {
    motor_index: usize,
    props_out: bool,
    airmode_idle: f32, // Motor idle value when in airmode at low throttle (0.0-1.0)
}

impl Freezable for QuadXMixer {}

impl CuTask for QuadXMixer {
    type Input<'m> = input_msg!('m, ControlInputs, BodyCommand);
    type Output<'m> = CuMsg<EscCommand>;
    type Resources<'r> = ();

    fn new(config: Option<&ComponentConfig>, _resources: Self::Resources<'_>) -> CuResult<Self>
    where
        Self: Sized,
    {
        let motor_index = cfg_usize(config, "motor_index", 0)?;
        if motor_index >= QUADX_MIX.len() {
            return Err(CuError::from("motor_index out of range for QuadX"));
        }
        let props_out = match config {
            Some(cfg) => cfg.get::<bool>("props_out")?.unwrap_or(true),
            None => true,
        };
        let airmode_idle = cfg_f32(config, "airmode_idle_percent", 8.0)? / 100.0;

        Ok(Self {
            motor_index,
            props_out,
            airmode_idle: airmode_idle.clamp(0.0, 0.3), // Max 30% idle
        })
    }

    fn process<'i, 'o>(
        &mut self,
        _ctx: &CuContext,
        input: &Self::Input<'i>,
        output: &mut Self::Output<'o>,
    ) -> CuResult<()> {
        let (ctrl_msg, cmd_msg) = *input;
        let _ctrl_tov = expect_tov_time(ctrl_msg.tov)?;
        let cmd_tov = expect_tov_time(cmd_msg.tov)?;
        let output_tov = Tov::Time(cmd_tov);
        let Some(ctrl) = ctrl_msg.payload() else {
            output.tov = output_tov;
            host_status!(output.metadata, format!("m{} disarm", self.motor_index));
            output.set_payload(EscCommand::disarm());
            return Ok(());
        };

        let command = match cmd_msg.payload() {
            Some(cmd) if ctrl.armed => {
                let (roll_coeff, pitch_coeff, mut yaw_coeff) = QUADX_MIX[self.motor_index];
                if self.props_out {
                    yaw_coeff = -yaw_coeff;
                }
                let mix = cmd.roll.get::<ratio>() * roll_coeff
                    + cmd.pitch.get::<ratio>() * pitch_coeff
                    + cmd.yaw.get::<ratio>() * yaw_coeff;
                let throttle = ctrl.throttle.get::<ratio>().clamp(0.0, 1.0);

                // Apply airmode idle at low throttle (for control authority during power loops)
                // When throttle < 50%, scale from idle to normal. Above 50%, normal mixing.
                let motor = if throttle < 0.5 {
                    // Low throttle: blend from idle (at 0%) to normal (at 50%)
                    let blend = throttle * 2.0; // 0.0 at 0%, 1.0 at 50%
                    let base = self.airmode_idle * (1.0 - blend) + throttle * blend;
                    (base + mix).clamp(0.0, 1.0)
                } else {
                    // High throttle: normal mixing
                    (throttle + mix).clamp(0.0, 1.0)
                };

                let throttle_raw = (motor * 2047.0) as u16;
                EscCommand {
                    throttle: throttle_raw.max(DSHOT_MIN_ARM_CMD),
                    request_telemetry: true,
                }
            }
            _ => EscCommand::disarm(),
        };

        #[cfg(any(feature = "std", feature = "textlogs"))]
        {
            let mut state = MOTOR_LOG.lock();
            if self.motor_index < state.len() {
                state[self.motor_index] = command.throttle;
            }
        }

        if self.motor_index == 0 {
            debug_rl!(_ctrl_tov, {
                let state = MOTOR_LOG.lock();
                debug!(
                    "motors cmd0={} cmd1={} cmd2={} cmd3={}",
                    state[0], state[1], state[2], state[3]
                );
            });
        }

        output.tov = output_tov;
        host_status!(
            output.metadata,
            format!(
                "m{} {}% {}",
                self.motor_index,
                dshot_percent(command.throttle),
                command.throttle
            )
        );
        output.set_payload(command);
        Ok(())
    }
}
fn expect_tov_time(tov: Tov) -> CuResult<CuTime> {
    match tov {
        Tov::Time(time) => Ok(time),
        Tov::Range(range) => {
            info!(
                "tov mismatch: expected time, got range start={} end={}",
                range.start.as_nanos(),
                range.end.as_nanos()
            );
            Err(CuError::from("Expected TOV::Time"))
        }
        Tov::None => {
            info!("tov mismatch: expected time, got none");
            Err(CuError::from("Expected TOV::Time"))
        }
    }
}

#[cfg(feature = "std")]
fn mode_tag(mode: FlightMode) -> &'static str {
    match mode {
        FlightMode::Angle => "ANG",
        FlightMode::Acro => "ACR",
        FlightMode::PositionHold => "POS",
    }
}

#[cfg(feature = "std")]
fn throttle_percent(throttle: f32) -> u16 {
    (throttle.clamp(0.0, 1.0) * 100.0).round() as u16
}

#[cfg(feature = "std")]
fn dshot_percent(raw: u16) -> u16 {
    ((u32::from(raw) * 100 + 1023) / 2047) as u16
}

fn dt_or_fallback(last_time: &mut Option<CuTime>, now: CuTime, fallback: CuDuration) -> CuDuration {
    let dt = last_time.map(|prev| now - prev);
    *last_time = Some(now);
    match dt {
        Some(duration) if duration > CuDuration::MIN => duration,
        _ => fallback,
    }
}

fn normalize_percent(raw: f32) -> f32 {
    let value = if raw > 1.0 { raw / 100.0 } else { raw };
    value.clamp(0.0, 1.0)
}

fn normalize_expo(raw: f32) -> f32 {
    normalize_percent(raw)
}

fn apply_expo(value: f32, expo: f32) -> f32 {
    let abs = value.abs();
    let weight = expo * abs * abs * abs + (1.0 - expo);
    value * weight
}

fn cfg_f32(config: Option<&ComponentConfig>, key: &str, default: f32) -> CuResult<f32> {
    let value = match config {
        Some(cfg) => cfg.get::<f64>(key)?,
        None => None,
    };
    Ok(value.map(|v| v as f32).unwrap_or(default))
}

fn cfg_u32(config: Option<&ComponentConfig>, key: &str, default: u32) -> CuResult<u32> {
    let value = match config {
        Some(cfg) => cfg.get::<u32>(key)?,
        None => None,
    };
    Ok(value.unwrap_or(default))
}

fn cfg_bool(config: Option<&ComponentConfig>, key: &str, default: bool) -> CuResult<bool> {
    let value = match config {
        Some(cfg) => cfg.get::<bool>(key)?,
        None => None,
    };
    Ok(value.unwrap_or(default))
}

fn cfg_usize(config: Option<&ComponentConfig>, key: &str, default: usize) -> CuResult<usize> {
    let value = match config {
        Some(cfg) => cfg.get::<u32>(key)?,
        None => None,
    };
    Ok(value.map(|v| v as usize).unwrap_or(default))
}
