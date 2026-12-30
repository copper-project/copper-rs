# RoboRacer VESC bench

The [Linux bench](../bench.ron) reads motor and IMU telemetry over USB.
It has no drive producer. The racing simulator opens no USB device.

## What to buy

For telemetry alone, use the [USB bench shopping list](../../../components/bridges/cu_vesc/README.md).
For the full car, the [Ambimat RoboRacer Core Kit](https://orders.ambimat.com/product/roboracer-core-kit/)
pairs the TRAMPA VESC 6 MkVI with a Traxxas Slash 4×4 Brushless (68454-4)
and Velineon V3200 motor (3,200 rpm/V). International orders require a
locally sourced 3S battery and charger.

## Which port?

Connect the MkVI USB socket to the Linux host. In [vesc.ron](../vesc.ron),
`jetson.serial0` names the first Linux serial resource. It selects neither
a Jetson GPIO UART nor a VESC UART header. The bench opens `serial0_dev`
in nonblocking mode at 115200 baud. This setting does not configure the
controller's UARTs.

[Linux assigns the USB device number at connection time](https://f1tenth.readthedocs.io/en/main/getting_started/firmware/drive_workspace.html).
The default `/dev/ttyACM0` may belong to another device.

## First connection

1. Secure the car on a stand with every wheel clear. Keep people and cables
   away from moving parts. Check the controller revision, connectors and
   power requirements against the [board manual](https://trampa.co.uk/wp-content/uploads/2023/12/VESC-6-Mk6.pdf)
   and [RoboRacer setup guide](https://f1tenth.readthedocs.io/en/main/getting_started/firmware/firmware_vesc.html).
2. Close VESC Tool and any ROS serial driver. Compare `ls -l /dev/serial/by-id/`
   before and after connecting USB. Set `serial0_dev` to the controller's
   persistent path. If none appears, identify the new `/dev/ttyACM*` device
   and verify its identity and read/write permissions before proceeding.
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
