//! In-memory VESC firmware peer. Uses only framed bytes at the host boundary.
use super::*;
use embedded_io::ErrorKind;

#[derive(Default)]
pub struct Controller {
    pub sample: Feedback,
    pub applied: Option<Drive>,
    servo: u16,
    parser: Parser,
    reply: Vec<u8>,
}
impl Controller {
    fn respond(&mut self, p: &[u8]) {
        let mut buf = [0; 33];
        let n = frame(&mut buf, p);
        self.reply.extend_from_slice(&buf[..n]);
    }
}
impl embedded_io::ErrorType for Controller {
    type Error = ErrorKind;
}
impl SerialIo for Controller {
    fn try_read(&mut self, bytes: &mut [u8]) -> Result<usize, ErrorKind> {
        let n = bytes.len().min(self.reply.len());
        bytes[..n].copy_from_slice(&self.reply[..n]);
        self.reply.drain(..n);
        Ok(n)
    }
    fn try_write(&mut self, bytes: &[u8]) -> Result<usize, ErrorKind> {
        for &b in bytes {
            let Some(p) = self.parser.push(b) else {
                continue;
            };
            match p {
                [50, 0, 0, 0x81, 0x80] => {
                    let mut data = [0; 12];
                    data[..5].copy_from_slice(p);
                    data[5..9].copy_from_slice(&self.sample.erpm.to_be_bytes());
                    data[9..11].copy_from_slice(&self.sample.decivolts.to_be_bytes());
                    data[11] = self.sample.fault;
                    self.respond(&data);
                }
                [65, 1, 0xf8] => {
                    let mut data = [0; 28];
                    data[..3].copy_from_slice(p);
                    for (dest, x) in data[3..27]
                        .as_chunks_mut::<4>()
                        .0
                        .iter_mut()
                        .zip(self.sample.accel_g.into_iter().chain(self.sample.gyro_dps))
                    {
                        dest.copy_from_slice(&x.to_be_bytes());
                    }
                    self.respond(&data);
                }
                [12, h, l] => self.servo = u16::from_be_bytes([*h, *l]),
                [op @ (6 | 7), a, b, c, d] => {
                    let current = i32::from_be_bytes([*a, *b, *c, *d]);
                    if current >= 0 && self.servo <= 1000 {
                        self.applied = Some(Drive {
                            servo: self.servo,
                            milliamps: if *op == 7 { -current } else { current },
                        });
                    }
                }
                _ => (),
            }
        }
        Ok(bytes.len())
    }
}
