# Hokuyo UST-10LX

The [Copper driver](src/lib.rs) reads 270° scans over Ethernet at 40 Hz.
It implements SCIP 2.0 directly in Rust. For a separate open-source host
implementation, see the [URG library](https://github.com/UrgNetwork/urg_library)
and [Hokuyo’s ROS 2 driver](https://github.com/Hokuyo-aut/urg_node2).

Use `cu_hokuyo::Hokuyo` as a Copper source with output `cu_hokuyo::Scan`.
Set `config: {"address": "192.168.0.10:10940"}` to the scanner's IP and TCP port.
Poll faster than 40 Hz. An incomplete frame produces no scan.

The [UST-10LX data sheet](docs/UST-10LX.pdf) comes from
[Hokuyo USA](https://www.hokuyo-usa.com/application/files/6716/8451/4574/Hokuyo_-_UST-10LX_-_Spec_Sheet_-_Final.pdf).
The [UST communication protocol](https://sousarbarb.github.io/inesctec_mrdt_hangfa_discovery_q2/assets/sensors/lidar2d/hokuyo_ust-10lx/hokuyo_ust-10lx_ust-communication-protocol.pdf)
defines the continuous MD command and line checksums.

Steps 0 through 1080 cover −135° to +135° about forward, positive left.
Raw distances are in millimeters. Reject values below 60. Rated white-target
range is 10 m. Tov spans the active 18.75 ms of the 25 ms revolution.
The first packet anchors the sensor clock at host receipt, so measure
transport delay and mount extrinsics before using scans for control.

Hardware verification is pending. With propulsion disabled, check scan rate,
center range to a measured target, left/right ordering, clock rollover and
shutdown before integrating with motion control.
