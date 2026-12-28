#![cfg_attr(not(feature = "std"), no_std)]
//! VESC short USB/UART frames. One outstanding pair of requests, one
//! coherent feedback sample, no blocking or queued actuator setpoints.
use bincode::{Decode, Encode};
use cu_serial::SerialIo;
use cu29::cubridge::{BridgeChannel, BridgeChannelConfig, BridgeChannelSet, CuBridge};
use cu29::prelude::*;
use serde::{Deserialize, Serialize};

#[cfg(feature = "std")]
pub mod emulator;

#[derive(
    Default, Copy, Clone, Debug, PartialEq, Serialize, Deserialize, Encode, Decode, Reflect,
)]
pub struct Feedback {
    pub erpm: i32,
    pub decivolts: i16,
    pub fault: u8,
    pub accel_g: [f32; 3],
    pub gyro_dps: [f32; 3],
}

#[derive(
    Default, Copy, Clone, Debug, PartialEq, Serialize, Deserialize, Encode, Decode, Reflect,
)]
pub struct Drive {
    /// Servo position in thousandths of travel.
    pub servo: u16,
    /// Positive motor current or negative regenerative braking magnitude.
    pub milliamps: i32,
}

const VALUES: [u8; 5] = [50, 0, 0, 0x81, 0x80];
const IMU: [u8; 3] = [65, 1, 0xf8];

fn crc(bytes: &[u8]) -> u16 {
    let mut c = 0u16;
    for &b in bytes {
        c ^= (b as u16) << 8;
        for _ in 0..8 {
            c = if c & 0x8000 != 0 {
                c << 1 ^ 0x1021
            } else {
                c << 1
            };
        }
    }
    c
}

fn frame(out: &mut [u8], payload: &[u8]) -> usize {
    let end = payload.len() + 2;
    out[..2].copy_from_slice(&[2, payload.len() as u8]);
    out[2..end].copy_from_slice(payload);
    out[end..end + 2].copy_from_slice(&crc(payload).to_be_bytes());
    out[end + 2] = 3;
    end + 3
}

#[derive(Default)]
struct Parser {
    bytes: [u8; 32],
    len: usize,
}
impl Parser {
    // Only accept lengths from the supported request and response set.
    fn push(&mut self, b: u8) -> Option<&[u8]> {
        if self.len == 0 && b != 2 {
            return None;
        }
        if self.len == 1 && !matches!(b, 3 | 5 | 12 | 27 | 28) {
            self.len = usize::from(b == 2);
            return None;
        }
        if self.len >= 2 && self.len == self.bytes[1] as usize + 4 {
            let end = self.len - 2;
            self.len = 0;
            if b == 3 && self.bytes[end..end + 2] == crc(&self.bytes[2..end]).to_be_bytes() {
                return Some(&self.bytes[2..end]);
            }
            self.len = usize::from(b == 2);
            return None;
        }
        self.bytes[self.len] = b;
        self.len += 1;
        None
    }
}

/// Nonblocking protocol session shared by Copper and the simulated USB link.
pub struct Link<S> {
    pub serial: S,
    parser: Parser,
    pending: [u8; 18],
    offset: usize,
    requested: Option<u64>,
    values: Option<(i32, i16, u8)>,
}
impl<S: SerialIo> Link<S> {
    pub fn new(serial: S) -> Self {
        Self {
            serial,
            parser: Parser::default(),
            pending: [0; 18],
            offset: 18,
            requested: None,
            values: None,
        }
    }
    fn flush(&mut self) -> CuResult<()> {
        if self.offset < 18 {
            self.offset += self
                .serial
                .try_write(&self.pending[self.offset..])
                .map_err(|_| CuError::from("VESC serial write failed"))?;
        }
        Ok(())
    }
    /// Poll in monotonic microseconds. Discard incomplete pairs after 50 ms.
    pub fn poll(&mut self, now: u64) -> CuResult<Option<Feedback>> {
        self.flush()?;
        if self
            .requested
            .is_some_and(|t| now.saturating_sub(t) >= 50_000)
        {
            self.requested = None;
            self.values = None;
            self.parser.len = 0;
            let mut discard = [0; 128];
            self.serial
                .try_read(&mut discard)
                .map_err(|_| CuError::from("VESC serial read failed"))?;
        }
        if self.requested.is_none() && self.offset == 18 {
            let n = frame(&mut self.pending, &VALUES);
            frame(&mut self.pending[n..], &IMU);
            self.offset = 0;
            self.flush()?;
            self.requested = Some(now);
        }
        let mut buf = [0; 128];
        let n = self
            .serial
            .try_read(&mut buf)
            .map_err(|_| CuError::from("VESC serial read failed"))?;
        let mut result = None;
        for &b in &buf[..n] {
            let Some(p) = self.parser.push(b) else {
                continue;
            };
            if self.requested.is_none() {
                continue;
            }
            if p.len() == 12 && p.starts_with(&VALUES) {
                self.values = Some((
                    i32::from_be_bytes(p[5..9].try_into().unwrap()),
                    i16::from_be_bytes([p[9], p[10]]),
                    p[11],
                ));
            } else if matches!(p.len(), 27 | 28)
                && p.starts_with(&IMU)
                && let Some((erpm, decivolts, fault)) = self.values.take()
            {
                self.requested = None;
                let sample: [f32; 6] = core::array::from_fn(|i| {
                    f32::from_be_bytes(p[3 + 4 * i..7 + 4 * i].try_into().unwrap())
                });
                if sample.iter().all(|f| f.is_finite()) {
                    result = Some(Feedback {
                        erpm,
                        decivolts,
                        fault,
                        accel_g: sample[..3].try_into().unwrap(),
                        gyro_dps: sample[3..].try_into().unwrap(),
                    });
                }
            }
        }
        Ok(result)
    }
    pub fn drive(&mut self, d: Drive) -> CuResult<()> {
        if d.servo > 1000 || d.milliamps == i32::MIN {
            return Err("Invalid VESC command".into());
        }
        let [hi, lo] = d.servo.to_be_bytes();
        let [a, b, c, e] = d.milliamps.abs().to_be_bytes();
        if self.offset != 18 {
            return Err("VESC transmission pending".into());
        }
        // Poll requests can resume after backpressure. A delayed current
        // command must never be replayed on the next feedback cycle.
        let mut command = [0; 18];
        let n = frame(&mut command, &[12, hi, lo]);
        frame(
            &mut command[n..],
            &[if d.milliamps < 0 { 7 } else { 6 }, a, b, c, e],
        );
        match self.serial.try_write(&command) {
            Ok(18) => Ok(()),
            Ok(_) => Err("Incomplete VESC drive write, suffix discarded".into()),
            Err(_) => Err("VESC drive write failed".into()),
        }
    }
}

cu29::rx_channels! { feedback => Feedback }
cu29::tx_channels! { drive => Drive }
cu29::resources!(for<S> where S: Send + Sync + 'static { serial => Owned<S> });
#[derive(Reflect)]
#[reflect(from_reflect = false, no_field_bounds, type_path = false)]
pub struct Vesc<S> {
    #[reflect(ignore)]
    link: Link<S>,
    ready: bool,
    limit_ma: i32,
}
impl<S: 'static> cu29::reflect::TypePath for Vesc<S> {
    fn type_path() -> &'static str {
        "cu_vesc::Vesc"
    }
    fn short_type_path() -> &'static str {
        "Vesc"
    }
    fn type_ident() -> Option<&'static str> {
        Some("Vesc")
    }
    fn crate_name() -> Option<&'static str> {
        Some("cu_vesc")
    }
    fn module_path() -> Option<&'static str> {
        Some("cu_vesc")
    }
}
impl<S> Freezable for Vesc<S> {}
impl<S: SerialIo + Send + Sync + 'static> CuBridge for Vesc<S> {
    type Tx = TxChannels;
    type Rx = RxChannels;
    type Resources<'r> = Resources<S>;
    fn new(
        config: Option<&ComponentConfig>,
        _: &[BridgeChannelConfig<<Self::Tx as BridgeChannelSet>::Id>],
        _: &[BridgeChannelConfig<<Self::Rx as BridgeChannelSet>::Id>],
        resources: Self::Resources<'_>,
    ) -> CuResult<Self> {
        let limit_ma = config
            .map(|c| c.get::<i32>("limit_ma"))
            .transpose()?
            .flatten()
            .unwrap_or(0);
        Ok(Self {
            link: Link::new(resources.serial.0),
            ready: false,
            limit_ma,
        })
    }
    fn receive<'a, P: CuMsgPayload + 'a>(
        &mut self,
        ctx: &CuContext,
        _: &'static BridgeChannel<<Self::Rx as BridgeChannelSet>::Id, P>,
        msg: &mut CuMsg<P>,
    ) -> CuResult<()> {
        self.ready = false;
        let msg: &mut CuMsg<Feedback> = msg.downcast_mut()?;
        msg.clear_payload();
        msg.tov = Tov::None;
        if let Some(data) = self.link.poll(ctx.now().as_micros())? {
            self.ready = data.fault == 0;
            msg.set_payload(data);
            msg.tov = Tov::Time(ctx.now());
        }
        Ok(())
    }
    fn send<'a, P: CuMsgPayload + 'a>(
        &mut self,
        _: &CuContext,
        _: &'static BridgeChannel<<Self::Tx as BridgeChannelSet>::Id, P>,
        msg: &CuMsg<P>,
    ) -> CuResult<()> {
        let msg: &CuMsg<Drive> = msg.downcast_ref()?;
        if core::mem::take(&mut self.ready)
            && self.limit_ma > 0
            && let Some(&drive) = msg.payload()
        {
            if drive.milliamps.unsigned_abs() > self.limit_ma as u32 {
                return Err("VESC current limit exceeded".into());
            }
            self.link.drive(drive)?;
        }
        Ok(())
    }
}

#[cfg(all(test, feature = "std"))]
mod tests;
