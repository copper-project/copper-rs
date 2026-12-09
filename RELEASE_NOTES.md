# Release notes

## 1.4.0

Copper 1.4 adds typed teleoperation over the telemetry return link. Operator inputs can be latched values, latest values, or batches of events. Commands carry the observed CopperList ID so recorded inputs can be traced to the robot frame the operator saw. [Teleoperation example](examples/cu_teleops_deadman)

### Changes since 1.4.0-rc.2

- **Logging.** Windows releases the stream’s mapped section before trimming the final slab and uses positional writes for bulk chunks. The export tool’s `log-stats` reports encoded bytes once per output, including outputs consumed by several tasks. Per-edge sizes continue to describe memory use.
- **Startup and configuration.** Generated applications handle Ctrl-C during startup. Signed integer constants accept non-negative values, and configuration errors explain how to express enum variants in RON.
- **Flight controller and GStreamer.** The flight controller requires stationary gyro calibration before first arm. Keep it still during calibration. GStreamer reports pipeline failures and end-of-stream and supports optional reconnect with `reconnect_interval_ms`. An empty frame ring logs once per idle period.
- **Critical notices.** Copper builds check for notices for the installed derive crate version. Lookups are cached for 24 hours. Set `CARGO_NET_OFFLINE=true` to use cached notices only, or enable `disable-critical-update-checks` on `cu29` to skip the check.

### Upgrading

Set `cu29 = "~1.4.0"` and run `cargo update` to resolve stable 1.4 packages. This requirement accepts future 1.4 patch releases. The independently versioned `cu-bincode` and `cu-bincode-derive` packages advance from 2.3.0-rc.2 to 2.3.0. Direct consumers can use `~2.3.0`.
