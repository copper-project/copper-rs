use super::*;
use embedded_io::ErrorKind;
use emulator::Controller;
use std::collections::VecDeque;

// Independent short-frame vectors with CRC-16/XMODEM.
const POLL: &[u8] = &[
    2, 5, 50, 0, 0, 0x81, 0x80, 0xf1, 0x4c, 3, 2, 3, 65, 1, 0xf8, 0x77, 0xbb, 3,
];
const SPEED: &[u8] = &[
    2, 12, 50, 0, 0, 0x81, 0x80, 0xff, 0xff, 0xfc, 0x18, 0, 111, 0, 0x36, 0xc9, 3,
];
const INERTIAL: &[u8] = &[
    2, 28, 65, 1, 0xf8, 0, 0, 0, 0, 0, 0, 0, 0, 0x3f, 0x80, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0x42,
    0xb4, 0, 0, 0, 0x29, 0x65, 3,
];

#[derive(Default)]
struct Wire {
    rx: VecDeque<u8>,
    tx: Vec<u8>,
    chunk: usize,
}
impl embedded_io::ErrorType for Wire {
    type Error = ErrorKind;
}
impl SerialIo for Wire {
    fn try_read(&mut self, bytes: &mut [u8]) -> Result<usize, Self::Error> {
        let n = self.chunk.min(self.rx.len()).min(bytes.len());
        for v in &mut bytes[..n] {
            *v = self.rx.pop_front().unwrap();
        }
        Ok(n)
    }
    fn try_write(&mut self, bytes: &[u8]) -> Result<usize, Self::Error> {
        let n = self.chunk.min(bytes.len());
        self.tx.extend_from_slice(&bytes[..n]);
        Ok(n)
    }
}

#[test]
fn fragmented_serial_frames() {
    let mut link = Link::new(Wire {
        chunk: 1,
        ..Default::default()
    });
    for i in 0..18 {
        assert!(link.poll(i).unwrap().is_none());
    }
    assert_eq!(link.serial.tx, POLL);
    link.serial.rx.extend(SPEED);
    link.serial.rx.extend(INERTIAL);
    for i in 18..67 {
        assert!(link.poll(i).unwrap().is_none());
    }
    let f = link.poll(67).unwrap().unwrap();
    assert_eq!(f.erpm, -1000);
    assert_eq!(f.decivolts, 111);
    assert_eq!(f.gyro_dps, [0., 0., 90.]);
    assert_eq!(f.accel_g, [0., 0., 1.]);
    assert!(link.poll(68).unwrap().is_none());
}

#[test]
fn bad_crc_or_stale_pair_never_reuses_speed() {
    let mut link = Link::new(Wire {
        chunk: 128,
        ..Default::default()
    });
    link.serial.rx.extend(SPEED);
    link.serial.rx[10] ^= 1;
    link.serial.rx.extend(INERTIAL);
    assert!(link.poll(0).unwrap().is_none());
    link.serial.rx.extend(SPEED);
    assert!(link.poll(1).unwrap().is_none());
    assert!(link.poll(50_000).unwrap().is_none());
    link.serial.rx.extend(INERTIAL);
    assert!(link.poll(50_001).unwrap().is_none());
    link.serial.rx.extend(SPEED);
    link.serial.rx.extend(INERTIAL);
    assert!(link.poll(50_002).unwrap().is_some());
}

#[test]
fn servo_current_and_braking_frames() {
    let mut link = Link::new(Wire {
        chunk: 128,
        ..Default::default()
    });
    let servo = [2, 3, 12, 1, 244, 0xe9, 0xcb, 3];
    for (milliamps, bytes) in [(1000, [6, 0xe4, 0xf0]), (-1000, [7, 0x4e, 0xa1])] {
        link.serial.tx.clear();
        link.drive(Drive {
            servo: 500,
            milliamps,
        })
        .unwrap();
        assert_eq!(link.serial.tx[..8], servo);
        assert_eq!(
            link.serial.tx[8..],
            [2, 5, bytes[0], 0, 0, 3, 232, bytes[1], bytes[2], 3]
        );
    }
}

#[test]
fn bridge_requires_fresh_fault_free_feedback_and_explicit_limit() {
    let (ctx, _) = CuContext::new_mock_clock();
    let mut v = Vesc {
        link: Link::new(Controller::default()),
        ready: false,
        limit_ma: 0,
    };
    let mut rx = CuMsg::new(None::<Feedback>);
    let mut tx = CuMsg::new(Some(Drive {
        servo: 400,
        milliamps: -2000,
    }));
    for (limit, fault, allowed) in [(0, 0, false), (3000, 2, false), (3000, 0, true)] {
        v.limit_ma = limit;
        v.link.serial.sample.fault = fault;
        v.receive(&ctx, &RxChannels::FEEDBACK, &mut rx).unwrap();
        assert_eq!(rx.payload().unwrap().fault, fault);
        v.send(&ctx, &TxChannels::DRIVE, &tx).unwrap();
        assert_eq!(
            v.link.serial.applied.take(),
            if allowed { tx.payload().copied() } else { None }
        );
        v.send(&ctx, &TxChannels::DRIVE, &tx).unwrap();
        assert!(v.link.serial.applied.is_none());
    }
    tx.set_payload(Drive {
        servo: 500,
        milliamps: 3001,
    });
    v.receive(&ctx, &RxChannels::FEEDBACK, &mut rx).unwrap();
    assert!(v.send(&ctx, &TxChannels::DRIVE, &tx).is_err());
    assert!(v.link.serial.applied.is_none());
}

#[test]
fn stalled_drive_is_never_flushed_on_the_next_tick() {
    let mut link = Link::new(Wire {
        chunk: 8,
        ..Default::default()
    });
    assert!(
        link.drive(Drive {
            servo: 500,
            milliamps: 2000
        })
        .is_err()
    );
    link.serial.chunk = 128;
    link.poll(1).unwrap();
    assert_eq!(&link.serial.tx[8..], POLL);
}
