# RoboRacer VESC bench

The [Linux bench](../bench.ron) reads motor and IMU telemetry through
[cu-vesc](../../../components/bridges/cu_vesc/README.md). It has no drive
producer. Physical MkVI testing is pending.

## What to buy

- One [TRAMPA VESC 6 MkVI](https://trampa.co.uk/product/vesc6-mk6/) with onboard IMU.
- A Linux computer and one of the serial connections below.
- External power for the controller, with a matching lead. RoboRacer uses
  a 3S pack (11.1 V nominal). Use a compatible charger and verify polarity
  against the [MkVI manual](https://trampa.co.uk/wp-content/uploads/2023/12/VESC-6-Mk6.pdf).

Leave the motor and steering servo disconnected for the first test.

For the full car, the [Ambimat RoboRacer Core Kit](https://orders.ambimat.com/product/roboracer-core-kit/)
pairs the TRAMPA VESC 6 MkVI with a Traxxas Slash 4×4 Brushless (68454-4)
and Velineon V3200 motor (3,200 rpm/V). International orders require a
locally sourced 3S battery and charger.

## Choose one serial connection

| Connection | Hardware |
| --- | --- |
| Native UART | An SBC UART and a compatible cable to a VESC UART header |
| USB-to-UART | A serial adapter compatible with the VESC header’s logic levels |
| Controller USB | A data cable matching the MkVI socket, as in the [RoboRacer build](https://f1tenth.readthedocs.io/en/main/getting_started/firmware/firmware_vesc.html) |

For either UART connection, verify the pinout and logic levels for your
board revision. Enable VESC packet communication on the selected UART and
match `serial0_baudrate` to its firmware settings.

All three use the same [serial resource](../vesc.ron). The example binds
`serial` to `jetson.serial0` and defaults to `/dev/ttyACM0` at 115200 baud.

## First connection

1. Secure the car on a stand with every wheel clear. Keep people and cables
   away from moving parts. Check the controller revision, connectors and
   power requirements against the [board manual](https://trampa.co.uk/wp-content/uploads/2023/12/VESC-6-Mk6.pdf)
   and [RoboRacer setup guide](https://f1tenth.readthedocs.io/en/main/getting_started/firmware/firmware_vesc.html).
2. Close VESC Tool and any ROS serial driver. Set `serial0_dev` in
   [vesc.ron](../vesc.ron) to the host UART device or the persistent
   path under `/dev/serial/by-id/` when available. Verify device identity
   and read/write permissions.
3. Run `just vesc` from `examples/cu_racing`. Press **Ctrl+C** to stop.

Every half second the monitor reports electrical RPM, bus voltage, fault
code, acceleration in g and angular velocity in degrees per second. The
rate counts complete motor and IMU pairs. If none arrive, check port
permissions, IMU enablement and firmware support for [both requests](protocol.md).

At rest, check for near-zero ERPM and angular rates and about 1 g of
acceleration. Compare voltage and fault code with VESC Tool in a separate
session. Tilt the chassis by hand to check axis signs. The estimator uses
forward, left and up with positive yaw to the left.

## Before powered driving

The simulator’s steering range, gearing and current limits are specific to
its vehicle model. Measure steering travel, [calibrate wheel speed](https://f1tenth.readthedocs.io/en/main/getting_started/driving/drive_calib_odom.html)
and check sensor timing before using hardware feedback.

Keep drive disabled until the car has a deadman, an independent emergency
cutoff, a tested firmware timeout and calibrated current and braking limits.
Inhibit propulsion on stale or missing feedback. The bridge’s `limit_ma`
rejects excessive requests locally. It cannot change firmware limits or
cancel a command the controller has already accepted.
