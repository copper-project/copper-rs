# VESC wire reference

The [Copper bridge](../../../components/bridges/cu_vesc/src/lib.rs) uses the short packet subset of the upstream BLDC firmware. Compare the delivered firmware against the pinned [command IDs](https://github.com/vedderb/bldc/blob/87253a999e5a1b48315ca1260bdeacd83d8dc847/datatypes.h), [packet framing](https://github.com/vedderb/bldc/blob/87253a999e5a1b48315ca1260bdeacd83d8dc847/comm/packet.c), [command handlers](https://github.com/vedderb/bldc/blob/87253a999e5a1b48315ca1260bdeacd83d8dc847/comm/commands.c) and [IMU implementation](https://github.com/vedderb/bldc/blob/87253a999e5a1b48315ca1260bdeacd83d8dc847/imu/imu.c).

Wire order is big endian. Each frame has start byte 02, one payload length byte, payload including command ID, CRC-16/XMODEM over that payload and end byte 03. The CRC starts at zero with polynomial 0x1021. These are the complete read-only requests in hex.

| Request | Bytes | Expected payload after echoed ID and mask |
|---|---|---|
| GET_VALUES_SELECTIVE (50) | `02 05 32 00 00 81 80 f1 4c 03` | signed i32 ERPM, signed i16 input decivolts, u8 fault |
| GET_IMU_DATA (65) | `02 03 41 01 f8 77 bb 03` | XYZ acceleration in g then XYZ gyro in degrees/s, six float32 values and optional trailing controller ID |

The driver waits for values followed by IMU, rejects invalid CRCs and non-finite readings, and retries after 50 ms. Time of validity is host receipt time. USB buffering and sequential requests introduce skew. There is no request sequence number or sensor clock here.

TX sends servo position (12, signed i16 thousandths) followed by motor current (6, signed i32 mA) or braking current (7, positive i32 mA). Negative Copper effort requests braking. The commands are separate and unacknowledged. No reverse, firmware flashing, CAN forwarding or settings writes are provided.

## Offline checks

Run from `examples/cu_racing` with the car disconnected.

```sh
cargo test -r -p cu-vesc
cargo test -r -p cu-racing --example vesc --features bench
```

The first checks packet vectors, fragmented I/O, recovery and drive gating. The second connects the bench graph to the [firmware emulator](../../../components/bridges/cu_vesc/src/emulator.rs) through a Linux pseudo-terminal. The 3D simulator bypasses serial framing.
