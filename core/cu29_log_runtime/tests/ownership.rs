#![cfg(feature = "std")]

use cu29_clock::RobotClock;
use cu29_log::{CuLogEntry, CuLogLevel};
use cu29_log_runtime::{LoggerRuntime, NullLog, log, structured_log_bytes_total};
use cu29_traits::{CuResult, WriteStream};
use std::sync::{Arc, Mutex};

#[derive(Debug, Default)]
struct Output {
    events: Vec<u32>,
    flushes: usize,
}

#[derive(Debug)]
struct Sink(Arc<Mutex<Output>>);

impl WriteStream<CuLogEntry> for Sink {
    fn log(&mut self, entry: &CuLogEntry) -> CuResult<()> {
        self.0.lock().unwrap().events.push(entry.msg_index);
        Ok(())
    }

    fn last_log_bytes(&self) -> Option<usize> {
        Some(10)
    }

    fn flush(&mut self) -> CuResult<()> {
        self.0.lock().unwrap().flushes += 1;
        Ok(())
    }
}

fn logger(time: u64) -> (LoggerRuntime, Arc<Mutex<Output>>) {
    let (clock, mock) = RobotClock::mock();
    mock.set_value(time);
    let output = Arc::new(Mutex::new(Output::default()));
    (
        LoggerRuntime::init(clock, Sink(output.clone()), None::<NullLog>),
        output,
    )
}

fn entry(index: u32) -> CuLogEntry {
    CuLogEntry::new(index, CuLogLevel::Info)
}

#[test]
fn nested_scopes_workers_and_shutdown_preserve_ownership() {
    let (first, a) = logger(101);
    log(&mut entry(1)).unwrap();
    let (second, b) = logger(202);
    assert_eq!(first.bytes_total(), 10);
    assert_eq!(second.bytes_total(), 0);
    assert!(log(&mut entry(2)).is_err());
    let stale = second.handle();
    {
        let _outer = first.enter();
        let mut event = entry(3);
        log(&mut event).unwrap();
        assert_eq!(event.time, 101.into());
        let nested = std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| {
            let _inner = second.enter();
            log(&mut entry(4)).unwrap();
            assert_eq!(structured_log_bytes_total(), 10);
            panic!("unwind nested scope");
        }));
        assert!(nested.is_err());
        log(&mut entry(5)).unwrap();
        std::thread::scope(|scope| {
            scope.spawn(|| {
                let mut event = entry(6);
                stale.log(&mut event, "", &[]).unwrap();
                assert_eq!(event.time, 202.into());
                let _worker = stale.enter();
                log(&mut entry(7)).unwrap();
            });
        });
    }
    drop(second);
    assert_eq!(b.lock().unwrap().flushes, 1);
    assert_eq!(a.lock().unwrap().flushes, 0);
    assert!(stale.log(&mut entry(8), "", &[]).is_err());
    log(&mut entry(9)).unwrap();
    assert_eq!(first.bytes_total(), 40);
    drop(first);
    assert!(log(&mut entry(10)).is_err());
    assert_eq!(a.lock().unwrap().events, [1, 3, 5, 9]);
    assert_eq!(b.lock().unwrap().events, [4, 6, 7]);
}
