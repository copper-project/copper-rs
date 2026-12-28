# cu-gnss-imu

`GnssImu` combines timed inertial samples with delayed, fixed RTK position
and velocity. A 15-state error-state Kalman filter tracks position, velocity,
attitude and accelerometer and gyro biases. Quaternion propagation uses
specific force and removes gravity. A local WGS84 tangent approximation
is limited to a 1 km region around the survey origin.

## Inputs and setup

See the [racing navigation graph](../../../examples/cu_racing/navigation.ron)
for input ordering and configuration. Use a common clock for sensor
acquisition. The [u-blox GPS timestamp option](../../sources/cu_gnss_ublox/README.md)
provides the fix and accuracy stamps.

1. Set the origin latitude and longitude in degrees and ellipsoid height in
   meters. Start level on a surveyed heading. Yaw increases from east toward
   north. A single antenna cannot establish stationary heading.
2. Mount the IMU at the body origin or compensate externally. Rotate samples
   into forward, left, up. A stationary level IMU reads positive gravity on Z.
   Enter the offset from IMU to antenna in those axes in meters. The filter
   accounts for both antenna displacement and its velocity during rotation.
3. Supply `ImuPayload`, `GnssFixSolution` and `GnssAccuracy` in that order.
   The latter two must share a point timestamp and arrive together. The
   filter expects fixes at or behind the latest IMU sample. Reserve at least
   16 KiB of keyframe capacity for this task.

4. Optionally set `"stationary_calibration": true` and hold the car level
   and still for two seconds to measure gyro bias. Motion above 0.08 rad/s,
   a gravity residual above 0.6 m/s² or a gap over 20 ms latches a fault.
   Small constant rotations cannot be distinguished from bias. Navigation
   waits for a fix acquired at or after the end of calibration.

## Output and limits

`Navigation` has the latest integrated IMU timestamp. It reports local
position, forward and left speed, yaw and sideslip in SI units. Sideslip is
valid from 1 m/s planar speed. The horizontal uncertainty is the root sum of
east and north variances. Yaw uncertainty approximates the small body Z
rotation error near level. Fix age is relative to the state epoch. Include
state age separately when supervising the car.

The first valid fix sets position and velocity. Subsequent fixes pass a
six-dimensional innovation gate. The filter retains 128 IMU intervals,
splits an interval at the correction time and propagates back to the latest
sample. Worst-case work depends on delay. Profile on the target hardware.
A keyframe retains both filters and the active interval history.

Only valid differential 3D fixes with fixed carrier ambiguities qualify.
Reported horizontal, vertical and speed errors must be positive and at most
0.10 m, 0.25 m and 0.50 m/s. Missing or rejected fixes leave inertial
prediction available for up to 250 ms. The task clears output after 20 ms
without IMU data. A sample gap above 20 ms or invalid inertial data latches a
fault and requires reinitialization. Never hold a previous command indefinitely.

These gates and noise assumptions are experimental. Measure biases, vibration,
latency and antenna geometry before use. Long stationary periods, low
excitation and magnetic interference require separate heading validation.
This task has no magnetometer, steering or wheel input. Run
`cargo test -p cu-gnss-imu` for delay, rejection and keyframe tests and
`cargo test -p cu-racing estimate_slide` for a scripted vehicle maneuver.
