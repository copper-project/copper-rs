//! UST-10LX continuous distance scans over SCIP 2.0 TCP.
//! Configure address as an IP:port. One revolution takes 25 ms.
use bincode::{Decode, Encode};
use cu29::prelude::*;
use serde::{Deserialize, Serialize};
use std::{
    io::{ErrorKind, Read, Write},
    net::TcpStream,
    time::Duration,
};

pub const BEAMS: usize = 1081;
const COMMAND: &[u8] = b"MD0000108000000";

/// Right to left in 0.25 degree increments. Raw SCIP codes below 60
/// are invalid returns. Step 540 is forward.
#[derive(Clone, Default, Debug, Serialize, Deserialize, Encode, Decode, Reflect)]
pub struct Scan {
    pub ranges_mm: Vec<u16>,
}

pub fn bearing(step: usize) -> f32 {
    ((step as f32 - 540.) * 0.25).to_radians()
}

fn checked(line: &[u8]) -> CuResult<&[u8]> {
    let Some((&sum, data)) = line.split_last() else {
        return Err("Empty SCIP line".into());
    };
    if sum != (data.iter().fold(0u8, |a, b| a.wrapping_add(*b)) & 63) + 48 {
        return Err("SCIP checksum mismatch".into());
    }
    Ok(data)
}

fn decode(frame: &[u8]) -> CuResult<Option<(u32, Scan)>> {
    let mut lines = frame.split(|b| *b == 10);
    if lines.next() != Some(COMMAND) {
        return Err("Unexpected SCIP echo".into());
    }
    match checked(lines.next().unwrap_or_default())? {
        b"00" => return Ok(None),
        b"99" => (),
        _ => return Err("UST rejected MD command".into()),
    }
    let stamp = checked(lines.next().unwrap_or_default())?;
    if stamp.len() != 4 {
        return Err("Invalid UST clock".into());
    }
    let digit = |b: u8| -> CuResult<u32> {
        if !(48..=111).contains(&b) {
            return Err("Invalid SCIP digit".into());
        }
        Ok(u32::from(b - 48))
    };
    let mut tick = 0;
    for &b in stamp {
        tick = tick * 64 + digit(b)?;
    }
    let mut ranges_mm = Vec::with_capacity(BEAMS);
    let mut value = 0;
    let mut count = 0;
    for line in lines {
        for &b in checked(line)? {
            value = value * 64 + digit(b)?;
            count += 1;
            if count % 3 == 0 {
                if value > 30000 || ranges_mm.len() == BEAMS {
                    return Err("Invalid UST range data".into());
                }
                ranges_mm.push(value as u16);
                value = 0;
            }
        }
    }
    if count != BEAMS * 3 {
        return Err("Incomplete UST scan".into());
    }
    Ok(Some((tick, Scan { ranges_mm })))
}

#[derive(Reflect)]
pub struct Hokuyo {
    address: String,
    #[reflect(ignore)]
    socket: Option<TcpStream>,
    buffer: Vec<u8>,
    used: usize,
    epoch: Option<(u32, CuTime)>,
}

impl Freezable for Hokuyo {}

impl CuSrcTask for Hokuyo {
    type Resources<'r> = ();
    type Output<'m> = output_msg!(Scan);
    fn new(cfg: Option<&ComponentConfig>, _: ()) -> CuResult<Self> {
        Ok(Self {
            address: cfg
                .map(|c| c.get::<String>("address"))
                .transpose()?
                .flatten()
                .unwrap_or_else(|| "192.168.0.10:10940".into()),
            socket: None,
            buffer: vec![0; 8192],
            used: 0,
            epoch: None,
        })
    }
    fn start(&mut self, _: &CuContext) -> CuResult<()> {
        let address = self
            .address
            .parse()
            .map_err(|_| CuError::from("Expected UST IP:port"))?;
        let connect = || -> std::io::Result<TcpStream> {
            let mut s = TcpStream::connect_timeout(&address, Duration::from_secs(2))?;
            s.set_write_timeout(Some(Duration::from_secs(1)))?;
            s.write_all(COMMAND)?;
            s.write_all(b"\n")?;
            s.set_nonblocking(true)?;
            Ok(s)
        };
        self.socket = Some(connect().map_err(|e| CuError::new_with_cause("UST connection", e))?);
        self.used = 0;
        self.epoch = None;
        Ok(())
    }
    fn process<'o>(&mut self, ctx: &CuContext, out: &mut Self::Output<'o>) -> CuResult<()> {
        out.clear_payload();
        out.tov = Tov::None;
        let s = self.socket.as_mut().ok_or("UST disconnected")?;
        if self.used == self.buffer.len() {
            return Err("UST frame too large".into());
        }
        match s.read(&mut self.buffer[self.used..]) {
            Ok(0) => return Err("UST closed connection".into()),
            Ok(n) => self.used += n,
            Err(e) if e.kind() == ErrorKind::WouldBlock => (),
            Err(e) => return Err(CuError::new_with_cause("UST read", e)),
        }
        while let Some(end) = self.buffer[..self.used]
            .windows(2)
            .position(|v| v == b"\n\n")
        {
            let frame = decode(&self.buffer[..end]);
            self.buffer.copy_within(end + 2..self.used, 0);
            self.used -= end + 2;
            if let Some((tick, scan)) = frame? {
                // Anchor the 24-bit sensor clock to first receipt, then unwrap
                // millisecond deltas to avoid stamping every scan with TCP jitter.
                let now = ctx.now();
                let end = self.epoch.map_or(now, |(prev, t): (u32, CuTime)| {
                    (t + CuDuration::from_millis((tick.wrapping_sub(prev) & 0xffffff) as u64))
                        .min(now)
                });
                self.epoch = Some((tick, end));
                out.tov = Tov::Range(CuTimeRange {
                    start: end - CuDuration::from_micros(18750),
                    end,
                });
                out.set_payload(scan);
                break;
            }
        }
        Ok(())
    }
    fn stop(&mut self, _: &CuContext) -> CuResult<()> {
        if let Some(mut s) = self.socket.take() {
            s.write_all(b"QT\n")
                .map_err(|e| CuError::new_with_cause("UST stop", e))?;
        }
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    fn packet() -> Vec<u8> {
        assert!(decode(b"MD0000108000000\n00P").unwrap().is_none());
        let mut data = b"MD0000108000000\n99b\n00011".to_vec();
        for chunk in b"0?X".repeat(BEAMS).chunks(64) {
            data.push(10);
            data.extend(chunk);
            data.push((chunk.iter().map(|b| *b as usize).sum::<usize>() % 64 + 48) as u8);
        }
        data
    }
    #[test]
    fn stream() {
        let mut data = packet();
        let (tick, scan) = decode(&data).unwrap().unwrap();
        assert_eq!(tick, 1);
        assert_eq!(scan.ranges_mm, vec![1000; BEAMS]);
        data.pop();
        assert!(decode(&data).is_err());
    }

    #[test]
    fn tcp_stream() {
        let listener = std::net::TcpListener::bind("127.0.0.1:0").unwrap();
        let mut source = Hokuyo::new(None, ()).unwrap();
        source.address = listener.local_addr().unwrap().to_string();
        let ctx = CuContext::new_with_clock();
        source.start(&ctx).unwrap();
        let (mut peer, _) = listener.accept().unwrap();
        peer.set_read_timeout(Some(Duration::from_secs(2))).unwrap();
        let mut command = [0; 16];
        peer.read_exact(&mut command).unwrap();
        assert_eq!(&command, b"MD0000108000000\n");
        peer.write_all(b"MD0000108000000\n00P\n\nMD").unwrap();
        let mut out = CuMsg::default();
        source.process(&ctx, &mut out).unwrap();
        assert!(out.payload().is_none());
        peer.write_all(&packet()[2..]).unwrap();
        peer.write_all(b"\n\n").unwrap();
        let deadline = std::time::Instant::now() + Duration::from_secs(2);
        while out.payload().is_none() {
            assert!(std::time::Instant::now() < deadline);
            source.process(&ctx, &mut out).unwrap();
        }
        assert_eq!(out.payload().unwrap().ranges_mm.len(), BEAMS);
        source.stop(&ctx).unwrap();
        peer.read_exact(&mut command[..3]).unwrap();
        assert_eq!(&command[..3], b"QT\n");
    }
}
