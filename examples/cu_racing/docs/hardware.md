# RoboRacer VESC bench

The [Linux bench](../bench.ron) reads motor and IMU telemetry over USB.
It has no drive producer. The racing simulator opens no USB device.

## First connection

1. Secure the car on a stand with every wheel clear. Keep people and cables
   away from moving parts. Check the controller revision, connectors and
   power requirements against the [board manual](https://trampa.co.uk/wp-content/uploads/2023/12/VESC-6-Mk6.pdf)
   and [RoboRacer setup guide](https://f1tenth.readthedocs.io/en/main/getting_started/firmware/firmware_vesc.html).
2. Close VESC Tool and any ROS serial driver. Find the controller with
   `ls -l /dev/serial/by-id/`. Set `serial0_dev` in [vesc.ron](../vesc.ron)
   to its persistent path. The default is `/dev/ttyACM0`.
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
