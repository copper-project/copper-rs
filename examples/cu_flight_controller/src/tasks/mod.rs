#![allow(dead_code)]

pub use cu_flight_control::{AttitudeController, QuadXMixer, RateController};

use crate::messages::{
    AutoMissionLeg, AutoMissionTarget, AutonomyContext, AutonomyControl, AutonomyVelocityCommand,
    BatteryVoltage, ControlInputs, FlightMode, GeographicHeading, NavigationState,
};
use cu_ahrs::AhrsPose;
use cu_crsf::messages::RcChannelsPayload;
use cu_sensor_payloads::ImuPayload;
use cu29::bincode::{Decode, Encode};
use cu29::prelude::*;
use cu29::units::si::angle::{degree, radian};
use cu29::units::si::f32::{Angle, Ratio};
use cu29::units::si::ratio::ratio;
use cu29::units::si::thermodynamic_temperature::degree_celsius;

const LOG_PERIOD_MS: u64 = 500;
const HEAP_LOG_PERIOD_MS: u64 = 500;
const VTX_HEARTBEAT_PERIOD_MS: u64 = 1000;
const VTX_DRAW_PERIOD_MS: u64 = 250;
// Matches Betaflight ARMING_DISABLE_FLAGS_COUNT (log2(ARM_SWITCH) + 1).
const MSP_ARMING_DISABLE_FLAGS_COUNT: u8 = 29;
const VTX_WATERMARK_LINES: [&str; 3] = [" /\\_/\\ ", "( O O )", " > ^ <  [CU29]"];
const VTX_CELL_DIVISOR: u16 = 4;
const BATTERY_VREF_MV_DEFAULT: u32 = 3300;
const BATTERY_VBAT_SCALE_DEFAULT: u32 = 210;
const BATTERY_VBAT_RES_DIV_VAL_DEFAULT: u32 = 10;
const BATTERY_VBAT_RES_DIV_MULT_DEFAULT: u32 = 1;
const BATTERY_MIN_CELL_CENTIVOLTS_DEFAULT: u16 = 330;
const BATTERY_MAX_CELL_CENTIVOLTS_DEFAULT: u16 = 420;
const BATTERY_WARN_CELL_CENTIVOLTS_DEFAULT: u16 = 350;
const BATTERY_VOLTAGE_METER_SOURCE_ADC: u8 = 1;
const BATTERY_CURRENT_METER_SOURCE_NONE: u8 = 0;
const MSP_VOLTAGE_METER_ID_BATTERY_1: u8 = 10;
const MSP_VOLTAGE_METER_SENSOR_TYPE_ADC_RES_DIV: u8 = 0;
const MSP_VOLTAGE_METER_ADC_SUBFRAME_LEN: u8 = 5;
const MSP_API_PROTOCOL_VERSION: u8 = 1;
const MSP_API_VERSION_MAJOR: u8 = 1;
const MSP_API_VERSION_MINOR: u8 = 47;
const MSP_FC_VERSION_MAJOR: u8 = 4;
const MSP_FC_VERSION_MINOR: u8 = 4;
const MSP_FC_VERSION_PATCH: u8 = 0;

pub mod activity_led;
pub mod autonomy;
pub mod battery;
pub mod flow_msp;
pub mod gnss;
pub mod monitor;
pub mod vtx;

struct LogRateLimiter {
    last: OptionCuTime,
    period_ms: u64,
}

impl LogRateLimiter {
    const fn new(period_ms: u64) -> Self {
        Self {
            last: OptionCuTime::none(),
            period_ms,
        }
    }

    fn should_log(&mut self, now: CuTime) -> bool {
        if self.last.is_none() {
            self.last = now.into();
            return true;
        }
        if now - self.last.unwrap() >= CuDuration::from_millis(self.period_ms) {
            self.last = now.into();
            return true;
        }
        false
    }
}

#[macro_export]
macro_rules! debug_rl {
    ($state:expr, $now:expr, { $($body:tt)* }) => {{
        #[cfg(any(not(feature = "firmware"), feature = "textlogs"))]
        {
            let mut state = $state.lock();
            if state.should_log($now) {
                $($body)*
            }
        }
    }};
    ($state:expr, $now:expr, $($arg:tt)+) => {{
        debug_rl!($state, $now, { debug!($($arg)+); });
    }};
}

macro_rules! status_if_not_firmware {
    ($metadata:expr, $status:expr) => {{
        #[cfg(not(feature = "firmware"))]
        {
            $metadata.set_status($status);
        }
    }};
}

static LOG_TELEMETRY: spin::Mutex<LogRateLimiter> =
    spin::Mutex::new(LogRateLimiter::new(LOG_PERIOD_MS));
static LOG_IMU: spin::Mutex<LogRateLimiter> = spin::Mutex::new(LogRateLimiter::new(LOG_PERIOD_MS));
static LOG_RC: spin::Mutex<LogRateLimiter> = spin::Mutex::new(LogRateLimiter::new(LOG_PERIOD_MS));
#[derive(Debug, Clone, Copy, PartialEq, Eq, Encode, Decode, Reflect)]
enum StatusLabel {
    Disarmed,
    Calibrating,
    Angle,
    Air,
    Position,
    Auto,
}

impl StatusLabel {
    const fn as_str(self) -> &'static str {
        match self {
            StatusLabel::Disarmed => " XXX ",
            StatusLabel::Calibrating => " CAL ",
            StatusLabel::Angle => "ANGLE",
            StatusLabel::Air => " AIR ",
            StatusLabel::Position => " POS ",
            StatusLabel::Auto => "AUTO ",
        }
    }
}

fn clamp_u8(value: u16) -> u8 {
    value.min(u16::from(u8::MAX)) as u8
}

fn estimate_cell_count(voltage_centi: u16) -> Option<u8> {
    if voltage_centi == 0 {
        return None;
    }
    let cells = u32::from(voltage_centi).div_ceil(420);
    Some(clamp_u8(cells.min(u32::from(u8::MAX)) as u16))
}

#[derive(Reflect)]
pub struct ImuLogger {
    last_tov: Option<CuTime>,
}

impl Freezable for ImuLogger {
    fn freeze<E: cu29::bincode::enc::Encoder>(
        &self,
        encoder: &mut E,
    ) -> Result<(), cu29::bincode::error::EncodeError> {
        Encode::encode(&self.last_tov, encoder)
    }

    fn thaw<D: cu29::bincode::de::Decoder>(
        &mut self,
        decoder: &mut D,
    ) -> Result<(), cu29::bincode::error::DecodeError> {
        self.last_tov = Decode::decode(decoder)?;
        Ok(())
    }
}

impl CuSinkTask for ImuLogger {
    type Input<'m> = CuMsg<ImuPayload>;
    type Resources<'r> = ();

    fn new(_config: Option<&ComponentConfig>, _resources: Self::Resources<'_>) -> CuResult<Self>
    where
        Self: Sized,
    {
        Ok(Self { last_tov: None })
    }

    fn process<'i>(&mut self, _ctx: &CuContext, input: &Self::Input<'i>) -> CuResult<()> {
        if let Some(_payload) = input.payload() {
            let _tov_time = expect_tov_time(input.tov)?;
            debug_rl!(&LOG_IMU, _tov_time, {
                let payload = _payload;
                let tov_time = _tov_time;
                let tov_kind = 1_u8;
                let tov_start_ns = tov_time.as_nanos();
                let tov_end_ns = tov_time.as_nanos();
                let dt_us = match self.last_tov {
                    Some(prev) => (tov_time - prev).as_micros(),
                    None => 0,
                };
                self.last_tov = Some(tov_time);
                let gx_dps = payload
                    .gyro_x
                    .get::<cu29::units::si::angular_velocity::degree_per_second>();
                let gy_dps = payload
                    .gyro_y
                    .get::<cu29::units::si::angular_velocity::degree_per_second>();
                let gz_dps = payload
                    .gyro_z
                    .get::<cu29::units::si::angular_velocity::degree_per_second>();
                let temp_c = payload.temperature.get::<degree_celsius>();
                debug!(
                    "imu ax={} m.s⁻² ay={} m.s⁻² az={} m.s⁻² gx={} deg.s⁻¹ gy={} deg.s⁻¹ gz={} deg.s⁻¹ t={} °C tov_kind={} tov_start_ns={} tov_end_ns={} tov_dt_us={}",
                    payload.accel_x.value,
                    payload.accel_y.value,
                    payload.accel_z.value,
                    gx_dps,
                    gy_dps,
                    gz_dps,
                    temp_c,
                    tov_kind,
                    tov_start_ns,
                    tov_end_ns,
                    dt_us
                );
            });
        }
        Ok(())
    }
}

#[cfg(feature = "firmware")]
pub type Bmi088Source = cu_bmi088::Bmi088Source<
    cu_micoairh743::Bmi088Spi,
    cu_micoairh743::Bmi088AccCs,
    cu_micoairh743::Bmi088GyrCs,
    cu_micoairh743::Bmi088Delay,
>;
#[cfg(feature = "firmware")]
pub type Dps310Source = cu_dps310::Dps310Source<cu_micoairh743::Dps310I2c>;
#[cfg(feature = "firmware")]
pub type Ist8310Source = cu_ist8310::Ist8310Source<cu_micoairh743::Ist8310I2c>;

#[cfg(all(any(feature = "sim", feature = "bevymon"), not(feature = "firmware")))]
pub type Bmi088Source = crate::sim_support::SimBmi088Source;
#[cfg(all(any(feature = "sim", feature = "bevymon"), not(feature = "firmware")))]
pub type Dps310Source = crate::sim_support::SimDps310Source;
#[cfg(all(any(feature = "sim", feature = "bevymon"), not(feature = "firmware")))]
pub type Ist8310Source = crate::sim_support::SimIst8310Source;

#[derive(Reflect)]
pub struct MagneticTrueHeading {
    declination_deg: f32,
}

impl Freezable for MagneticTrueHeading {}

impl CuTask for MagneticTrueHeading {
    type Input<'m> = CuMsg<AhrsPose>;
    type Output<'m> = CuMsg<GeographicHeading>;
    type Resources<'r> = ();

    fn new(config: Option<&ComponentConfig>, _resources: Self::Resources<'_>) -> CuResult<Self>
    where
        Self: Sized,
    {
        Ok(Self {
            declination_deg: cfg_f32(config, "declination_deg", 0.0)?,
        })
    }

    fn process<'i, 'o>(
        &mut self,
        _ctx: &CuContext,
        input: &Self::Input<'i>,
        output: &mut Self::Output<'o>,
    ) -> CuResult<()> {
        let tov_time = expect_tov_time(input.tov)?;
        output.tov = Tov::Time(tov_time);

        let Some(pose) = input.payload() else {
            status_if_not_firmware!(output.metadata, "hdg none");
            output.clear_payload();
            return Ok(());
        };

        let yaw_rad = pose.yaw.get::<radian>();
        if !yaw_rad.is_finite() || !self.declination_deg.is_finite() {
            status_if_not_firmware!(output.metadata, "hdg nan");
            output.clear_payload();
            return Ok(());
        }

        let Some(heading_deg) = heading_from_yaw_deg(yaw_rad.to_degrees(), self.declination_deg)
        else {
            status_if_not_firmware!(output.metadata, "hdg bad");
            output.clear_payload();
            return Ok(());
        };

        output.set_payload(GeographicHeading {
            heading: Angle::new::<degree>(heading_deg),
        });
        status_if_not_firmware!(
            output.metadata,
            format!("hdg {}", heading_deg.round() as i16)
        );
        Ok(())
    }
}

impl Freezable for BatteryVoltage {}
impl Freezable for GeographicHeading {}
impl Freezable for AutoMissionLeg {}
impl Freezable for NavigationState {}
impl Freezable for AutoMissionTarget {}
impl Freezable for AutonomyContext {}
impl Freezable for AutonomyVelocityCommand {}
impl Freezable for AutonomyControl {}

#[derive(Clone, Copy, Reflect, Encode, Decode)]
#[bincode(crate = "cu29::bincode")]
enum ArmSwitch {
    AwaitLow,
    Disarmed,
    Armed,
}

impl ArmSwitch {
    fn update(&mut self, requested: bool, imu_ready: bool) -> bool {
        *self = match (*self, requested, imu_ready) {
            (_, false, _) => Self::Disarmed,
            (Self::Armed, true, _) | (Self::Disarmed, true, true) => Self::Armed,
            _ => Self::AwaitLow,
        };
        matches!(self, Self::Armed)
    }
}

#[derive(Reflect)]
pub struct RcMapper {
    arm_switch: ArmSwitch,
    last_calibrated_imu: Option<CuTime>,
    rc_min: u16,
    rc_mid: u16,
    rc_max: u16,
    deadband: u16,
    arm_channel: usize,
    arm_min: u16,
    arm_max: u16,
    mode_channel: Option<usize>,
    mode_low_max: Option<u16>,
    mode_mid_max: Option<u16>,
    auto_channel: Option<usize>,
    auto_min: u16,
    auto_max: u16,
}

impl Freezable for RcMapper {
    fn freeze<E: cu29::bincode::enc::Encoder>(
        &self,
        encoder: &mut E,
    ) -> Result<(), cu29::bincode::error::EncodeError> {
        Encode::encode(&self.arm_switch, encoder)?;
        Encode::encode(&self.last_calibrated_imu, encoder)
    }
    fn thaw<D: cu29::bincode::de::Decoder>(
        &mut self,
        decoder: &mut D,
    ) -> Result<(), cu29::bincode::error::DecodeError> {
        self.arm_switch = Decode::decode(decoder)?;
        self.last_calibrated_imu = Decode::decode(decoder)?;
        Ok(())
    }
}

impl CuTask for RcMapper {
    type Input<'m> = input_msg!('m, RcChannelsPayload, ImuPayload);
    type Output<'m> = CuMsg<ControlInputs>;
    type Resources<'r> = ();

    fn new(config: Option<&ComponentConfig>, _resources: Self::Resources<'_>) -> CuResult<Self>
    where
        Self: Sized,
    {
        let arm_cfg = match config {
            Some(cfg) => cfg.get::<u32>("arm_channel")?,
            None => None,
        };
        let mut arm_channel = arm_cfg.map(|v| v as usize).unwrap_or(3);
        if arm_channel > 15 {
            warning!(
                "rc mapper arm_channel {} out of range, clamping to 15",
                arm_channel
            );
            arm_channel = 15;
        }
        let arm_min = cfg_u16(config, "arm_min", 1700)?;
        let arm_max = cfg_u16(config, "arm_max", 1811)?;
        let mode_cfg = match config {
            Some(cfg) => cfg.get::<u32>("mode_channel")?.map(|v| v as usize),
            None => None,
        };
        let mode_low_max = match config {
            Some(cfg) => cfg
                .get::<u32>("mode_low_max")?
                .map(|v| v.min(u16::MAX as u32) as u16),
            None => None,
        };
        let mode_mid_max = match config {
            Some(cfg) => cfg
                .get::<u32>("mode_mid_max")?
                .map(|v| v.min(u16::MAX as u32) as u16),
            None => None,
        };
        let auto_channel = match config {
            Some(cfg) => cfg.get::<u32>("auto_channel")?.map(|v| v as usize),
            None => None,
        };
        let auto_min = cfg_u16(config, "auto_min", 600)?;
        let auto_max = cfg_u16(config, "auto_max", 1400)?;

        info!(
            "rc mapper cfg arm_channel={:?} arm_min={} arm_max={} mode_channel={:?} mode_low_max={} mode_mid_max={} auto_channel={:?} auto_min={} auto_max={}",
            arm_cfg,
            arm_min,
            arm_max,
            mode_cfg,
            mode_low_max.unwrap_or(0),
            mode_mid_max.unwrap_or(0),
            auto_channel,
            auto_min,
            auto_max
        );

        Ok(Self {
            arm_switch: ArmSwitch::AwaitLow,
            last_calibrated_imu: None,
            rc_min: cfg_u16(config, "rc_min", 172)?,
            rc_mid: cfg_u16(config, "rc_mid", 992)?,
            rc_max: cfg_u16(config, "rc_max", 1811)?,
            deadband: cfg_u16(config, "rc_deadband", 0)?,
            arm_channel,
            arm_min,
            arm_max,
            mode_channel: mode_cfg,
            mode_low_max,
            mode_mid_max,
            auto_channel,
            auto_min,
            auto_max,
        })
    }

    fn process<'i, 'o>(
        &mut self,
        ctx: &CuContext,
        inputs: &Self::Input<'i>,
        output: &mut Self::Output<'o>,
    ) -> CuResult<()> {
        let (rc_msg, imu) = *inputs;
        if imu.payload().is_some() {
            self.last_calibrated_imu = Some(expect_tov_time(imu.tov)?);
        }
        let tov_time = expect_tov_time(rc_msg.tov)?;
        let Some(rc) = rc_msg.payload() else {
            output.tov = Tov::Time(tov_time);
            status_if_not_firmware!(output.metadata, "rc none");
            output.clear_payload();
            return Ok(());
        };

        let channels = &rc.inner().0;
        let roll = normalize_axis(channels.first().copied().unwrap_or(self.rc_mid), self);
        let pitch = -normalize_axis(channels.get(1).copied().unwrap_or(self.rc_mid), self);
        let throttle = normalize_throttle(
            channels.get(2).copied().unwrap_or(self.rc_min),
            self.rc_min,
            self.rc_max,
        );
        let yaw = normalize_axis(channels.get(3).copied().unwrap_or(self.rc_mid), self);

        let arm_value = channels.get(self.arm_channel).copied().unwrap_or(0);
        let requested = arm_value >= self.arm_min && arm_value <= self.arm_max;
        let imu_ready = self.last_calibrated_imu.is_some_and(|t| {
            ctx.now()
                .as_nanos()
                .checked_sub(t.as_nanos())
                .is_some_and(|age| age <= IMU_MAX_GAP_NS)
        });
        if requested && matches!(self.arm_switch, ArmSwitch::Disarmed) && !imu_ready {
            warning!("arm rejected: wait for stationary IMU calibration and cycle arm switch");
        }
        let armed = self.arm_switch.update(requested, imu_ready);

        let mode = match self.mode_channel.and_then(|idx| channels.get(idx).copied()) {
            Some(value) => {
                let (low_max, mid_max) = match (self.mode_low_max, self.mode_mid_max) {
                    (Some(low), Some(mid)) => (low, mid),
                    _ => {
                        let low = ((self.rc_min as u32 + self.rc_mid as u32) / 2) as u16;
                        let mid = ((self.rc_mid as u32 + self.rc_max as u32) / 2) as u16;
                        (low, mid)
                    }
                };
                if value <= low_max {
                    FlightMode::Acro
                } else if value <= mid_max {
                    FlightMode::Angle
                } else {
                    FlightMode::PositionHold
                }
            }
            None => FlightMode::Angle,
        };
        let auto_value = self
            .auto_channel
            .and_then(|idx| channels.get(idx).copied())
            .unwrap_or(0);
        let auto = self.auto_channel.is_some()
            && auto_value >= self.auto_min
            && auto_value <= self.auto_max;

        debug_rl!(&LOG_RC, tov_time, {
            let mode_channel = self.mode_channel.unwrap_or(0);
            let mode_value = self
                .mode_channel
                .and_then(|idx| channels.get(idx).copied())
                .unwrap_or(0);
            debug!(
                "rc ch0={} ch1={} ch2={} ch3={} ch4={} ch5={} ch6={} ch7={} ch8={} ch9={} ch10={} ch11={} ch12={} ch13={} ch14={} ch15={} arm_ch0={} arm_raw={} armed={} mode_ch0={} mode_raw={} mode={} mode_low_max={} mode_mid_max={} auto_ch0={} auto_raw={} auto={} auto_min={} auto_max={}",
                channels[0],
                channels[1],
                channels[2],
                channels[3],
                channels[4],
                channels[5],
                channels[6],
                channels[7],
                channels[8],
                channels[9],
                channels[10],
                channels[11],
                channels[12],
                channels[13],
                channels[14],
                channels[15],
                self.arm_channel,
                arm_value,
                armed,
                mode_channel,
                mode_value,
                mode_label(mode),
                self.mode_low_max.unwrap_or(0),
                self.mode_mid_max.unwrap_or(0),
                self.auto_channel.unwrap_or(0),
                auto_value,
                auto,
                self.auto_min,
                self.auto_max
            );
        });

        output.tov = Tov::Time(tov_time);
        output.set_payload(ControlInputs {
            roll: Ratio::new::<ratio>(roll),
            pitch: Ratio::new::<ratio>(pitch),
            yaw: Ratio::new::<ratio>(yaw),
            throttle: Ratio::new::<ratio>(throttle),
            armed,
            mode,
            auto,
        });
        status_if_not_firmware!(
            output.metadata,
            format!(
                "{} {} T{}%",
                if armed { "ARM" } else { "DIS" },
                if auto { "AUT" } else { mode_tag(mode) },
                throttle_percent(throttle)
            )
        );
        Ok(())
    }
}

const IMU_MAX_GAP_NS: u64 = 30_000_000;

#[derive(Default, Reflect, Encode, Decode)]
#[bincode(crate = "cu29::bincode")]
struct StillWindow {
    start_ns: u64,
    last_ns: u64,
    samples: u32,
    initial_gyro: [f32; 3],
    initial_accel: [f32; 3],
    sum: [f32; 3],
}

#[derive(Reflect)]
pub struct ImuCalibrator {
    bias: Option<[f32; 3]>,
    window: StillWindow,
    duration_ns: u64,
    required_samples: u32,
}

impl Freezable for ImuCalibrator {
    fn freeze<E: cu29::bincode::enc::Encoder>(
        &self,
        encoder: &mut E,
    ) -> Result<(), cu29::bincode::error::EncodeError> {
        Encode::encode(&self.bias, encoder)?;
        Encode::encode(&self.window, encoder)
    }

    fn thaw<D: cu29::bincode::de::Decoder>(
        &mut self,
        decoder: &mut D,
    ) -> Result<(), cu29::bincode::error::DecodeError> {
        self.bias = Decode::decode(decoder)?;
        self.window = Decode::decode(decoder)?;
        Ok(())
    }
}

impl ImuCalibrator {
    fn observe(&mut self, now: u64, accel: [f32; 3], gyro: [f32; 3]) -> Option<[f32; 3]> {
        if self.bias.is_some() {
            return self.bias;
        }
        // Acceleration in m/s² and angular speed in rad/s. Free fall and
        // steady rotation can both have very low sample-to-sample variation.
        let accel_sq = accel.iter().map(|v| v * v).sum::<f32>();
        let gyro_sq = gyro.iter().map(|v| v * v).sum::<f32>();
        if !(8.8 * 8.8..=10.8 * 10.8).contains(&accel_sq) || !(0.0..=0.1 * 0.1).contains(&gyro_sq) {
            self.window = StillWindow::default();
            return None;
        }
        let w = &mut self.window;
        if w.samples == 0
            || now <= w.last_ns
            || now - w.last_ns > IMU_MAX_GAP_NS
            || (0..3).any(|i| {
                (gyro[i] - w.initial_gyro[i]).abs() > 0.025
                    || (accel[i] - w.initial_accel[i]).abs() > 0.5
            })
        {
            *w = StillWindow {
                start_ns: now,
                initial_gyro: gyro,
                initial_accel: accel,
                ..Default::default()
            };
        }
        w.last_ns = now;
        w.samples += 1;
        for (sum, v) in w.sum.iter_mut().zip(gyro) {
            *sum += v;
        }
        if now - w.start_ns >= self.duration_ns && w.samples >= self.required_samples {
            self.bias = Some(w.sum.map(|v| v / w.samples as f32));
            info!("imu gyro calibration ready");
        }
        self.bias
    }
}

impl CuTask for ImuCalibrator {
    type Input<'m> = CuMsg<ImuPayload>;
    type Output<'m> = CuMsg<ImuPayload>;
    type Resources<'r> = ();

    fn new(config: Option<&ComponentConfig>, _resources: ()) -> CuResult<Self> {
        let duration_ms = cfg_u32(config, "cal_ms", 3000)?;
        let period_ms = cfg_u32(config, "sample_period_ms", 10)?.max(1);
        Ok(Self {
            bias: None,
            window: StillWindow::default(),
            duration_ns: u64::from(duration_ms) * 1_000_000,
            required_samples: cfg_u32(config, "cal_samples", duration_ms / period_ms)?.max(2),
        })
    }

    fn process(
        &mut self,
        _ctx: &CuContext,
        imu_msg: &Self::Input<'_>,
        output: &mut Self::Output<'_>,
    ) -> CuResult<()> {
        output.tov = imu_msg.tov;
        output.clear_payload();
        let Some(imu) = imu_msg.payload() else {
            return Ok(());
        };
        let now = expect_tov_time(imu_msg.tov)?.as_nanos();
        let Some(bias) = self.observe(
            now,
            [imu.accel_x.value, imu.accel_y.value, imu.accel_z.value],
            [imu.gyro_x.value, imu.gyro_y.value, imu.gyro_z.value],
        ) else {
            status_if_not_firmware!(output.metadata, "waiting for still IMU");
            return Ok(());
        };
        let accel_mps2 = [imu.accel_x.value, imu.accel_y.value, imu.accel_z.value];
        let gyro_rad = [
            imu.gyro_x.value - bias[0],
            imu.gyro_y.value - bias[1],
            imu.gyro_z.value - bias[2],
        ];
        let temp_c = imu.temperature.get::<degree_celsius>();

        status_if_not_firmware!(output.metadata, "ok");
        output.set_payload(ImuPayload::from_raw(accel_mps2, gyro_rad, temp_c));
        Ok(())
    }
}

fn normalize_axis(raw: u16, cfg: &RcMapper) -> f32 {
    let raw_i = raw as i32;
    let mid_i = cfg.rc_mid as i32;
    let deadband = cfg.deadband as i32;
    if (raw_i - mid_i).abs() <= deadband {
        return 0.0;
    }
    if raw >= cfg.rc_mid {
        let denom = cfg.rc_max.saturating_sub(cfg.rc_mid) as f32;
        if denom <= 0.0 {
            return 0.0;
        }
        ((raw - cfg.rc_mid) as f32 / denom).clamp(0.0, 1.0)
    } else {
        let denom = cfg.rc_mid.saturating_sub(cfg.rc_min) as f32;
        if denom <= 0.0 {
            return 0.0;
        }
        -((cfg.rc_mid - raw) as f32 / denom).clamp(0.0, 1.0)
    }
}

fn normalize_throttle(raw: u16, min: u16, max: u16) -> f32 {
    if max <= min {
        return 0.0;
    }
    let span = (max - min) as f32;
    (raw.saturating_sub(min) as f32 / span).clamp(0.0, 1.0)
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

fn mode_label(mode: FlightMode) -> &'static str {
    match mode {
        FlightMode::Angle => "angle",
        FlightMode::Acro => "air",
        FlightMode::PositionHold => "position",
    }
}

#[cfg(not(feature = "firmware"))]
fn mode_tag(mode: FlightMode) -> &'static str {
    match mode {
        FlightMode::Angle => "ANG",
        FlightMode::Acro => "ACR",
        FlightMode::PositionHold => "POS",
    }
}

#[cfg(not(feature = "firmware"))]
fn throttle_percent(throttle: f32) -> u16 {
    (throttle.clamp(0.0, 1.0) * 100.0).round() as u16
}

fn wrap_heading_deg(value: f32) -> f32 {
    let mut wrapped = libm::fmodf(value, 360.0);
    if wrapped < 0.0 {
        wrapped += 360.0;
    }
    wrapped
}

fn heading_from_yaw_deg(yaw_deg: f32, declination_deg: f32) -> Option<f32> {
    if !yaw_deg.is_finite() || !declination_deg.is_finite() {
        return None;
    }
    let heading_deg = wrap_heading_deg(-yaw_deg + declination_deg);
    heading_deg.is_finite().then_some(heading_deg)
}

fn heading_from_mag_xy_deg(mag_x: f32, mag_y: f32, declination_deg: f32) -> Option<f32> {
    if !mag_x.is_finite() || !mag_y.is_finite() || !declination_deg.is_finite() {
        return None;
    }
    let heading_deg = wrap_heading_deg(libm::atan2f(mag_y, mag_x).to_degrees() + declination_deg);
    heading_deg.is_finite().then_some(heading_deg)
}

fn heading_from_mag_level_deg(
    mag_x: f32,
    mag_y: f32,
    mag_z: f32,
    roll_rad: f32,
    pitch_rad: f32,
    declination_deg: f32,
) -> Option<f32> {
    if !mag_x.is_finite()
        || !mag_y.is_finite()
        || !mag_z.is_finite()
        || !roll_rad.is_finite()
        || !pitch_rad.is_finite()
        || !declination_deg.is_finite()
    {
        return None;
    }

    // Project body-frame magnetic vector into a level frame using roll/pitch.
    // Body axes are aerospace/NED: X forward, Y right, Z down.
    let sin_r = libm::sinf(roll_rad);
    let cos_r = libm::cosf(roll_rad);
    let sin_p = libm::sinf(pitch_rad);
    let cos_p = libm::cosf(pitch_rad);

    let horizontal_x = mag_x * cos_p + mag_z * sin_p;
    let horizontal_y = mag_x * sin_r * sin_p + mag_y * cos_r - mag_z * sin_r * cos_p;
    let horizontal_norm2 = horizontal_x * horizontal_x + horizontal_y * horizontal_y;
    if !horizontal_norm2.is_finite() || horizontal_norm2 <= 1.0e-12 {
        return None;
    }

    let heading_deg =
        wrap_heading_deg(libm::atan2f(horizontal_y, horizontal_x).to_degrees() + declination_deg);
    heading_deg.is_finite().then_some(heading_deg)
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

fn cfg_u16(config: Option<&ComponentConfig>, key: &str, default: u16) -> CuResult<u16> {
    let value = match config {
        Some(cfg) => cfg.get::<u32>(key)?,
        None => None,
    };
    Ok(value
        .map(|v| v.min(u16::MAX as u32) as u16)
        .unwrap_or(default))
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn motion_and_sample_gaps_restart_prearm_calibration() {
        let stationary = [0.0, 0.0, 9.81];
        let gyro = [0.01, 0.0, 0.0];
        let mut cal = ImuCalibrator {
            duration_ns: 50_000_000,
            required_samples: 5,
            bias: None,
            window: StillWindow::default(),
        };
        let mut now = 0;
        for (accel, rate) in [
            ([0.0; 3], gyro),
            (stationary, [0.2; 3]),
            ([1.0, 0.0, 9.81], gyro),
            (stationary, [0.06, 0.0, 0.0]),
            (stationary, [f32::NAN; 3]),
        ] {
            for _ in 0..4 {
                now += 10_000_000;
                assert!(cal.observe(now, stationary, gyro).is_none());
            }
            now += 10_000_000;
            assert!(cal.observe(now, accel, rate).is_none());
        }
        for _ in 0..4 {
            now += 10_000_000;
            assert!(cal.observe(now, stationary, gyro).is_none());
        }
        now += 100_000_000;
        for _ in 0..5 {
            assert!(cal.observe(now, stationary, gyro).is_none());
            now += 10_000_000;
        }
        let bias = cal.observe(now, stationary, gyro).unwrap();
        assert!((bias[0] - gyro[0]).abs() < 1e-6);
        assert_eq!(
            cal.observe(now + 10_000_000, [0.0; 3], [2.0; 3]),
            Some(bias)
        );
    }

    #[test]
    fn rejected_arm_requires_release_and_subsequent_rearm_uses_accepted_calibration() {
        let mut arm = ArmSwitch::AwaitLow;
        assert!(!arm.update(true, true));
        assert!(!arm.update(false, false));
        assert!(!arm.update(true, false));
        assert!(!arm.update(true, true));
        assert!(!arm.update(false, true));
        assert!(arm.update(true, true));
        assert!(arm.update(true, false));
        assert!(!arm.update(false, true));
        assert!(arm.update(true, true));
    }

    fn assert_heading_close(actual: f32, expected: f32) {
        let err = (actual - expected + 540.0).rem_euclid(360.0) - 180.0;
        assert!(
            err.abs() < 1.0e-3,
            "heading mismatch: actual={actual} expected={expected} err={err}"
        );
    }

    #[test]
    fn heading_from_mag_xy_applies_declination_and_wraps() {
        assert_heading_close(
            heading_from_mag_xy_deg(1.0, 0.0, 12.5).expect("finite heading"),
            12.5,
        );
        assert_heading_close(
            heading_from_mag_xy_deg(1.0, 0.0, -10.0).expect("finite heading"),
            350.0,
        );
    }

    #[test]
    fn heading_from_mag_xy_uses_east_as_positive() {
        assert_heading_close(
            heading_from_mag_xy_deg(0.0, 1.0, 0.0).expect("finite heading"),
            90.0,
        );
        assert_heading_close(
            heading_from_mag_xy_deg(0.0, -1.0, 0.0).expect("finite heading"),
            270.0,
        );
    }

    #[test]
    fn heading_from_mag_xy_rejects_non_finite_inputs() {
        assert!(heading_from_mag_xy_deg(f32::NAN, 0.0, 0.0).is_none());
        assert!(heading_from_mag_xy_deg(1.0, 0.0, f32::NAN).is_none());
    }

    #[test]
    fn heading_from_yaw_converts_ahrs_sign_to_compass_convention() {
        assert_heading_close(
            heading_from_yaw_deg(90.0, 0.0).expect("finite heading"),
            270.0,
        );
        assert_heading_close(
            heading_from_yaw_deg(-90.0, 0.0).expect("finite heading"),
            90.0,
        );
        assert_heading_close(
            heading_from_yaw_deg(350.0, 20.0).expect("finite heading"),
            30.0,
        );
    }

    #[test]
    fn heading_from_mag_level_removes_pitch_induced_flip() {
        // World field in NED: north=20uT, east=0uT, down=45uT.
        // At +30 deg pitch and no yaw, raw atan2(mag_y,mag_x) would flip to 180 deg.
        let pitch = 30.0_f32.to_radians();
        let mag_x = 20.0 * libm::cosf(pitch) - 45.0 * libm::sinf(pitch);
        let mag_y = 0.0;
        let mag_z = 20.0 * libm::sinf(pitch) + 45.0 * libm::cosf(pitch);

        assert_heading_close(
            heading_from_mag_xy_deg(mag_x, mag_y, 0.0).expect("raw heading"),
            180.0,
        );
        assert_heading_close(
            heading_from_mag_level_deg(mag_x, mag_y, mag_z, 0.0, pitch, 0.0)
                .expect("level heading"),
            0.0,
        );
    }

    #[test]
    fn heading_from_mag_level_rejects_degenerate_horizontal_projection() {
        assert!(
            heading_from_mag_level_deg(0.0, 0.0, 42.0, 0.0, 0.0, 0.0).is_none(),
            "no horizontal magnetic component should not produce heading"
        );
    }
}
