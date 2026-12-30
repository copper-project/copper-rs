# cu-vesc

The [Copper bridge](src/lib.rs) speaks the serial protocol of the
[open-source VESC motor controller firmware](https://github.com/vedderb/bldc).
It reads motor and IMU telemetry and can command steering, propulsion and
braking. Drive output is disabled by default.

Bind the bridge’s `serial` resource to a nonblocking serial port supplied by
your Copper resource provider. The provider configures the port and line
settings. The bridge handles VESC framing and request timing.

Use `cu_vesc::Vesc<S>` with `S: cu_serial::SerialIo + Send + Sync + 'static`.
For example, a provider named `board` can expose the port as `serial0`.

```ron
resources: {"serial": "board.serial0"},
```

- `feedback` publishes `Feedback` after both replies arrive. It includes
  electrical RPM, bus voltage in decivolts, fault code, acceleration in g
  and angular velocity in degrees per second.
- `drive` accepts `Drive` with servo position in thousandths of travel and
  signed current in mA. Negative current requests braking. Sending requires
  fresh fault-free feedback and a positive `limit_ma`. The default is zero.
