# Release notes

## 1.3.4

The Zenoh bridge now limits bincode decoding to 16 MiB per incoming message and per Copper attachment. Applications with larger messages can set a different budget in bytes with the third type argument to `ZenohBridge<Tx, Rx, LIMIT>`. Existing two-argument bridge aliases use the default. The 1.3 wire format is unchanged.

Structured log batches now drain on the CopperList worker to avoid blocking at rollover. The runtime also rejects out-of-range integer configuration values. GStreamer startup diagnostics omit pipeline credentials, Linux disables readahead on writable log slabs, and generated templates build without the warnings addressed in #1640.

Copper builds check for critical notices for the installed derive crate version and cache each lookup for 24 hours. Set `CARGO_NET_OFFLINE=true` to read cached notices only, or enable `disable-critical-update-checks` on `cu29` to skip the check. [#1786](https://github.com/copper-project/copper-rs/pull/1786)

Set `cu29 = "~1.3.4"` and run `cargo update`. Packages advancing to 1.3.4 include `cargo-cunew`, `cu-gstreamer`, `cu-zenoh-bridge`, `cu29`, `cu29-derive`, `cu29-runtime`, `cu29-unifiedlog`.

## 1.3.3

### Fixes

- On STM32, Copper leaves the DWT cycle counter running between clock reads. Firmware can sample the same counter independently. Copper must sample it at least once per wrap, with fewer than 2³² core cycles between reads. Counter-to-time conversion also uses cheaper arithmetic on 32-bit targets.
- `cu-logmon` tracks each component’s maximum duration directly within the reporting window. A zero-duration sample counts toward the ranking, and each new window starts with a fresh set of maxima.
- The runtime stores per-message I/O byte counts in pointer-width atomics, avoiding 64-bit atomic operations on 32-bit targets. The public monitoring statistics still expose 64-bit byte counts.

[Backport for Copper 1.3 (#1616)](https://github.com/copper-project/copper-rs/pull/1616)

### Packages and upgrading

`cu29`, `cu29-clock`, `cu29-runtime`, and `cu-logmon` advance to **1.3.3**. Set `cu29 = "~1.3.3"` and run `cargo update` to pick up the clock and runtime fixes. Applications using the monitor can select `cu-logmon = "~1.3.3"`.

## 1.3.2

This patch fixes section byte accounting while preserving the Copper 1.3 public APIs, configuration, Rust 1.95 minimum, and log encapsulation.

### Fixes

- The no-op logger rotates sections at their configured capacity, rejects entries that cannot fit in an empty section, and rejects section sizes that cannot be represented by the log format. This prevents long-running no-op logging from overflowing section counters. ([#1553](https://github.com/copper-project/copper-rs/pull/1553))
- Log streams check encoded byte counts before updating section headers. Oversized or overflowing counts return an error without publishing a truncated or wrapped header. Stream position comes from the section byte counter. ([#1555](https://github.com/copper-project/copper-rs/pull/1555))

### Packages and upgrading

Only `cu29` and `cu29-unifiedlog` advance to **1.3.2**. `cu29` requires `cu29-unifiedlog = "~1.3.2"` so upgrading the main crate selects the fixed logger. Other packages retain their released versions.

Use `cu29 = "~1.3.2"`, then run `cargo update`. Applications depending directly on `cu29-unifiedlog` can use `~1.3.2`. Existing log encodings remain unchanged; use the producing application's matching decoder for replay.

## 1.3.1

This patch fixes runtime shutdown, concurrent logging, image payloads, and project scaffolding while preserving Copper 1.3 APIs, configuration, and v2 log encapsulation.

### Fixes

- Failed or panicking iterations release their unfinished CopperList before shutdown. Completed output still drains, partial output stays unpublished, and the application can restart. ([#1531](https://github.com/copper-project/copper-rs/pull/1531), [#1533](https://github.com/copper-project/copper-rs/pull/1533))
- Concurrent log sections retain their ownership generations during allocation and rollover. Free capacity remains available while another encoder runs, and stale streams rebind without treating an encoding error as a revoked section. This includes the logger fix already merged into the release branch. ([#1532](https://github.com/copper-project/copper-rs/pull/1532), [#1535](https://github.com/copper-project/copper-rs/pull/1535))
- Shared-memory images implement `Clone` and `Default` without requiring the underlying storage to implement those traits; cloning retains the buffer handle. ([#1525](https://github.com/copper-project/copper-rs/pull/1525))
- Bevy's demo keeps the runtime on the main thread, including when asynchronous CopperList I/O is enabled. ([#1528](https://github.com/copper-project/copper-rs/pull/1528))
- The published workspace template includes its graph/schedule viewer helper. This fix is already available in `cargo-cunew` 1.3.1. ([#1505](https://github.com/copper-project/copper-rs/pull/1505))
- Lossless recording fixtures drain asynchronous output, Windows UDP integration fixtures use delivery settings suitable for CI, and RRT* satisfies newer Clippy checks. ([#1534](https://github.com/copper-project/copper-rs/pull/1534), [#1504](https://github.com/copper-project/copper-rs/pull/1504), [#1506](https://github.com/copper-project/copper-rs/pull/1506))

### Packages

The following packages advance to **1.3.1**: `cu29`, `cu29-runtime`, `cu29-derive`, `cu29-unifiedlog`, `cu-sensor-payloads`, `cu29-logstream-udp`, and `cu-rrt-star`. `cargo-cunew` 1.3.1 was already published. Other package versions remain unchanged. `cu29` signals this maintenance release without republishing every crate.

### Upgrading

Use `cu29 = "~1.3.1"`, then run `cargo update`. Update directly selected affected components to `~1.3.1` as needed. The generated runtime requires `cu29-runtime` and `cu29-derive` 1.3.1 or newer within the 1.3 line. Update applications, recording peers, and replay/export tools together when they share payload types. The 1.3 log encodings remain unchanged.
