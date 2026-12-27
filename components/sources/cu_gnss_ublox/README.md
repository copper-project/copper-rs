# cu-gnss-ublox

u-blox UBX GNSS source for Copper.

This crate provides a Copper source task and UBX protocol parsing utilities for
u-blox receivers. It is intended to be bound to a serial resource through
Copper resource bindings.

It depends on `cu-gnss-payloads` for normalized output payloads.


## GPS measurement timestamps

The default source stamps UBX messages at processing time. Enable the
`gps-time` feature and set `"gps_tov": true` on the source to stamp all
three NAV-PVT outputs with their shared navigation epoch. This requires a
GPS-epoch Copper clock in lock or bounded holdover. Invalid or unresolved
time, future epochs and data older than one second yield `Tov::None`.
The payload remains available for diagnostics. Other messages are unchanged.
NAV-PVT iTOW gives millisecond resolution. Consumers must reject missing
timestamps and check fix quality separately.

## Linux PPS reference

Enable `linux-pps` to include GPS timestamps and
`cu_gnss_ublox::pps::LinuxPpsBundle`. Configure the receiver externally.
Use the [u-blox F9 interface description](https://content.u-blox.com/sites/default/files/u-blox-F9-HPG-1.30_InterfaceDescription_UBX-21046737.pdf)
and [LinuxPPS documentation](https://docs.kernel.org/driver-api/pps.html)
for your receiver and board.

1. Route a rising edge every GPS second to the LinuxPPS assert input.
   Configure output only when time is valid. Verify polarity and delay.
2. Send UBX-NAV-TIMEGPS regularly on a dedicated timing port, preferably
   at 10 Hz. Send NAV-PVT on the separate navigation port. The clock worker
   acquires lock before task startup and owns its port exclusively.
3. Set coarse host UTC within 250 ms and prevent wall clock steps during
   capture. Verify the kernel timestamps use real time. The adapter matches
   each valid GPS week, time of week and leap offset to the assert second.
   It measures elapsed time since that edge with a bracketed host clock
   read and subtracts it from Copper's raw counter. The serial arrival time
   does not determine the GPS epoch.
4. Measure capture error, including interrupt latency and receiver output
   delay. Replace the example budget below. Uncertainty also includes
   receiver time accuracy, read duration and a 1000 ppm allowance for
   relative slew since the edge. Verify this bound on the actual board.

Example RON fields for the resource and runtime follow. Include the usual
serial resource for navigation separately. Choose a distinct domain or
session when operating independent reference clocks.

```ron
resources: [
    (
        id: "gps",
        provider: "cu_gnss_ublox::pps::LinuxPpsBundle",
        config: {
            "device": "/dev/ttyUSB1",
            "baud": 115200,
            "assert": "/sys/class/pps/pps0/assert",
            "capture_error_ns": 100000,
        },
    ),
],
runtime: (
    clock: (
        parent: "gps.reference",
        sample_interval_ns: 50000000,
        max_error_ns: 1000000,
        max_age_ns: 2500000000,
    ),
),
```

Poll faster than the pulse rate. A poll with no new valid edge reports
no observation, so bounded holdover between edges is expected. Verify
lock, expiry and recovery with the motor disconnected. Check for wrong
edge selection and host time jumps against an independent reference.
`cargo test -p cu-gnss-ublox --features linux-pps` exercises synthetic
captures and UBX frames without opening devices.
