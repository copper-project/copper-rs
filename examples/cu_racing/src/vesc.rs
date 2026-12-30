//! Read-only serial bring-up. There is no producer for the drive channel.
use cu29::prelude::*;
type Vesc = cu_vesc::Vesc<cu_linux_resources::LinuxNonblockingSerialPort>;
#[copper_runtime(config = "bench.ron")]
struct Bench {}

#[derive(Default, Reflect)]
pub struct Monitor {
    count: u32,
    last: u64,
    sample: Option<cu_vesc::Feedback>,
}
impl Freezable for Monitor {}
impl CuSinkTask for Monitor {
    type Resources<'r> = ();
    type Input<'m> = CuMsg<cu_vesc::Feedback>;
    fn new(_: Option<&ComponentConfig>, _: ()) -> CuResult<Self> {
        Ok(Self::default())
    }
    fn process(&mut self, ctx: &CuContext, input: &Self::Input<'_>) -> CuResult<()> {
        if let Some(&f) = input.payload() {
            self.count += 1;
            self.sample = Some(f);
        }
        let now = ctx.now().as_micros();
        if now - self.last >= 500_000 {
            if let Some(f) = self.sample.take() {
                println!(
                    "{:.1} Hz  {} ERPM  {:.1} V  fault={}  accel(g)={:.3?}  gyro(deg/s)={:.2?}",
                    self.count as f64 * 1e6 / (now - self.last) as f64,
                    f.erpm,
                    f.decivolts as f32 / 10.,
                    f.fault,
                    f.accel_g,
                    f.gyro_dps
                );
            } else {
                eprintln!(
                    "No complete VESC feedback. Check serial port, firmware masks and IMU configuration."
                );
            }
            self.last = now;
            self.count = 0;
        }
        Ok(())
    }
}
fn main() -> CuResult<()> {
    let app = Bench::builder().build()?;
    app.run_until_shutdown()
        .map(|_| ())
        .map_err(|failure| failure.error)
}

#[cfg(all(test, target_os = "linux"))]
#[test]
fn bench_over_pseudo_terminal() {
    use cu_linux_resources::LinuxNonblockingSerialPort;
    use cu_serial::SerialIo;
    use serialport::SerialPort;
    let (master, slave) = serialport::TTYPort::pair().unwrap();
    let mut port = LinuxNonblockingSerialPort::from_native(master).unwrap();
    let mut config = read_configuration("bench.ron").unwrap();
    config
        .resources
        .iter_mut()
        .find(|r| r.id == "jetson")
        .unwrap()
        .config
        .as_mut()
        .unwrap()
        .set("serial0_dev", slave.name().unwrap());
    drop(slave);
    let mut app = Bench::builder()
        .with_config(config)
        .build()
        .unwrap()
        .start()
        .unwrap();
    let mut controller = cu_vesc::emulator::Controller::default();
    controller.sample.erpm = -1900;
    controller.sample.accel_g = [0., 0., 1.];
    let mut buf = [0; 128];
    for _ in 0..10 {
        app.run_one_iteration().unwrap();
        let n = port.try_read(&mut buf).unwrap();
        assert_eq!(controller.try_write(&buf[..n]).unwrap(), n);
        let m = controller.try_read(&mut buf).unwrap();
        assert_eq!(port.try_write(&buf[..m]).unwrap(), m);
        if app.inner().tasks().0.sample.is_some() {
            break;
        }
    }
    assert_eq!(app.inner().tasks().0.sample, Some(controller.sample));
    assert!(controller.applied.is_none());
    app.stop().unwrap();
}
