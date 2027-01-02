pub mod parser;

use crate::parser::{RefTime, generate_default_elevation_calibration};
use bincode::de::Decoder;
use bincode::enc::Encoder;
use bincode::error::{DecodeError, EncodeError};
use bincode::{Decode, Encode};
use cu_sensor_payloads::{PointCloud, PointCloudSoa};
use cu29::prelude::*;
use cu29::units::si::angle::radian;
use cu29::units::si::f32::{Angle, Length};
use cu29::units::si::length::meter;
use jiff::Timestamp;
use socket2::{Domain, Protocol, SockAddr, Socket, Type};
use std::io::ErrorKind;
use std::io::Read;
use std::net::SocketAddr;
use std::ops::{Deref, DerefMut};

/// By default, Hesai broadcasts on this address.
const DEFAULT_ADDR: &str = "0.0.0.0:2368";

/// Convert a Hesai return (azimuth, elevation, distance) to cartesian coordinates.
///
/// Follows the Hesai sensor frame used by HesaiLidar_SDK_2.0: azimuth is measured
/// from +y and increases clockwise seen from above (0° = +y, 90° = +x), and
/// elevation is measured up from the xy plane towards +z.
fn spherical_to_cartesian(
    azimuth: Angle,
    elevation: Angle,
    distance: Length,
) -> (Length, Length, Length) {
    let distance_m = distance.get::<meter>();
    let azimuth_rad = azimuth.get::<radian>();
    let elevation_rad = elevation.get::<radian>();

    let x = Length::new::<meter>(distance_m * elevation_rad.cos() * azimuth_rad.sin());
    let y = Length::new::<meter>(distance_m * elevation_rad.cos() * azimuth_rad.cos());
    let z = Length::new::<meter>(distance_m * elevation_rad.sin());
    (x, y, z)
}

#[derive(Reflect)]
#[reflect(from_reflect = false)]
pub struct Xt32 {
    #[reflect(ignore)]
    socket: Socket,
    #[reflect(ignore)]
    reftime: RefTime,
    #[reflect(ignore)]
    channel_elevations: [Angle; 32],
}

impl Xt32 {
    /// This give the matching timestamps between the UTC time to the Robot time.
    fn sync(&mut self, robot_clock: &RobotClock) {
        self.reftime = (Timestamp::now(), robot_clock.now());
    }
}

impl Freezable for Xt32 {}

const MAX_POINTS: usize = 32 * 10;

#[derive(Default, Clone, Debug, serde::Serialize, serde::Deserialize, Reflect)]
#[reflect(opaque, from_reflect = false)]
pub struct LidarCuMsgPayload(pub PointCloudSoa<MAX_POINTS>);

impl Deref for LidarCuMsgPayload {
    type Target = PointCloudSoa<MAX_POINTS>;

    fn deref(&self) -> &Self::Target {
        &self.0
    }
}

impl DerefMut for LidarCuMsgPayload {
    fn deref_mut(&mut self) -> &mut Self::Target {
        &mut self.0
    }
}

impl Encode for LidarCuMsgPayload {
    fn encode<E: Encoder>(&self, encoder: &mut E) -> Result<(), EncodeError> {
        self.0.encode(encoder)
    }
}

impl Decode<()> for LidarCuMsgPayload {
    fn decode<D: Decoder<Context = ()>>(decoder: &mut D) -> Result<Self, DecodeError> {
        Ok(Self(PointCloudSoa::<MAX_POINTS>::decode(decoder)?))
    }
}

// In each round of firing, the firing sequence is from Channel 1 to Channel 32.
// Assuming that the start time of a block is t, the laser firing time of Channel i is
// t + [1.512µs * (i-1) + 0.28µs ], i∈{1, 2, ..., 32}.
// in copper resolution as 1ns
// t + 1512ns * (i-1) + 280ns
fn channel_time(block_start: CuTime, i: u64) -> CuTime {
    block_start + CuDuration(1512 * (i - 1) + 280)
}

impl CuSrcTask for Xt32 {
    type Resources<'r> = ();
    type Output<'m> = output_msg!(LidarCuMsgPayload);

    fn new(config: Option<&ComponentConfig>, _resources: Self::Resources<'_>) -> CuResult<Self>
    where
        Self: Sized,
    {
        let addr: SocketAddr = if let Some(cfg) = config {
            let addr_str = cfg
                .get::<String>("socket_addr")?
                .unwrap_or(DEFAULT_ADDR.to_string());
            addr_str.as_str().parse().unwrap()
        } else {
            DEFAULT_ADDR.parse().unwrap()
        };

        let socket = Socket::new(Domain::IPV4, Type::DGRAM, Some(Protocol::UDP)).unwrap();
        socket.bind(&SockAddr::from(addr)).unwrap();
        socket.set_nonblocking(true).unwrap();

        // just a temporary value, it will be redone at start.
        let rt: RefTime = (Timestamp::now(), RobotClock::new().now());
        Ok(Xt32 {
            socket,
            reftime: rt,
            channel_elevations: generate_default_elevation_calibration(), // TODO: make the config able to override that
        })
    }
    fn start(&mut self, ctx: &CuContext) -> CuResult<()> {
        self.sync(ctx);
        Ok(())
    }
    fn process(&mut self, _ctx: &CuContext, new_msg: &mut Self::Output<'_>) -> CuResult<()> {
        let payload = new_msg.payload_mut().insert(LidarCuMsgPayload::default());
        let mut buf = [0u8; 1500];
        let size = match self.socket.read(&mut buf) {
            Ok(size) => size,
            Err(ref e) if e.kind() == ErrorKind::WouldBlock => {
                // Handle no data available (non-blocking behavior)
                new_msg.clear_payload();
                return Ok(());
            }
            Err(e) => return Err(CuError::new_with_cause("IO Error on UDP socket", e)), // Handle other errors
        };
        let lidar_packet = parser::parse_packet(&buf[..size])
            .map_err(|e| CuError::new_with_cause("Failed to parse Hesai UDP packet", e))?;
        let block_ts = lidar_packet
            .block_ts(&self.reftime)
            .map_err(|e| CuError::new_with_cause("Failed to get block timings", e))?;

        let mut min_tov = CuTime::MAX;
        let mut max_tov = CuTime::MIN;

        // let is_dual = lidar_packet.header.is_dual_return(); TODO: add dual return support
        for (block, block_start) in lidar_packet.blocks.iter().zip(block_ts) {
            let azimuth = block.azimuth();
            block.channels.iter().enumerate().for_each(|(i, c)| {
                let elevation = self.channel_elevations[i];
                let d = c.distance();
                let r = c.reflectivity();

                let (x, y, z) = spherical_to_cartesian(azimuth, elevation, d);
                let t = channel_time(block_start, i as u64 + 1);
                // TODO: we can precompute that from the packet itself in one shot.
                if t < min_tov {
                    min_tov = t;
                } else if t > max_tov {
                    max_tov = t;
                }
                payload.push(PointCloud::new_units(t, x, y, z, r, None));
            });
        }

        let tov_range = CuTimeRange {
            start: min_tov,
            end: max_tov,
        };
        new_msg.tov = Tov::Range(tov_range); // take the oldest timestamp
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::parser::Packet;
    use cu_udp_inject::PcapStreamer;
    use cu29::cutask::CuMsg;
    use cu29::units::si::angle::degree;

    fn xyz_m(azimuth_deg: f32, elevation_deg: f32, distance_m: f32) -> (f32, f32, f32) {
        let (x, y, z) = spherical_to_cartesian(
            Angle::new::<degree>(azimuth_deg),
            Angle::new::<degree>(elevation_deg),
            Length::new::<meter>(distance_m),
        );
        (x.get::<meter>(), y.get::<meter>(), z.get::<meter>())
    }

    fn assert_close(actual: (f32, f32, f32), expected: (f32, f32, f32)) {
        let eps = 1e-5;
        assert!(
            (actual.0 - expected.0).abs() < eps
                && (actual.1 - expected.1).abs() < eps
                && (actual.2 - expected.2).abs() < eps,
            "expected {expected:?}, got {actual:?}"
        );
    }

    #[test]
    fn azimuth_follows_hesai_axes() {
        // Azimuth starts on +y and turns clockwise seen from above (towards +x).
        assert_close(xyz_m(0.0, 0.0, 1.0), (0.0, 1.0, 0.0));
        assert_close(xyz_m(90.0, 0.0, 1.0), (1.0, 0.0, 0.0));
        assert_close(xyz_m(180.0, 0.0, 1.0), (0.0, -1.0, 0.0));
        assert_close(xyz_m(270.0, 0.0, 1.0), (-1.0, 0.0, 0.0));
    }

    #[test]
    fn increasing_azimuth_turns_clockwise_seen_from_above() {
        // Seen from above (looking down -z), clockwise motion has a negative
        // z component in the cross product of consecutive points.
        for step in 0..36 {
            let a = step as f32 * 10.0;
            let (x0, y0, _) = xyz_m(a, 0.0, 1.0);
            let (x1, y1, _) = xyz_m(a + 1.0, 0.0, 1.0);
            let cross_z = x0 * y1 - y0 * x1;
            assert!(cross_z < 0.0, "azimuth {a} deg turned counter-clockwise");
        }
    }

    #[test]
    fn elevation_and_range_are_preserved() {
        let (x, y, z) = xyz_m(37.0, 12.5, 8.0);
        assert!((z - 8.0 * 12.5f32.to_radians().sin()).abs() < 1e-5);
        assert!(((x * x + y * y + z * z).sqrt() - 8.0).abs() < 1e-5);
    }

    #[test]
    fn test_xt32() {
        let ctx = CuContext::new_with_clock();
        let mut streamer = PcapStreamer::new("tests/hesai-xt32-small.pcap", "127.0.0.1:2368");
        let config = ComponentConfig::new();

        let mut xt32 = Xt32::new(Some(&config), ()).unwrap();

        let new_payload = LidarCuMsgPayload::default();
        let mut new_msg = CuMsg::<LidarCuMsgPayload>::new(Some(new_payload));

        // Picking a timestamp from the beginning of the pcap file to align the robot clock with the capture + 1s buffer in the past because ref times are negative.
        let datetime = "2024-09-17T15:47:11.684855Z".parse::<Timestamp>().unwrap();

        xt32.reftime = (datetime, ctx.now());

        // The Hesai XT32 sends the 1076 byte packet followed by a 4 byte UDP sequence number.
        const PACKET_SIZE: usize = size_of::<Packet>() + 4;
        assert!(
            streamer
                .send_next::<PACKET_SIZE>()
                .expect("Failed to send next packet")
        );
        xt32.process(&ctx, &mut new_msg)
            .expect("Failed to process a packet from the capture");
        if let Some(payload) = new_msg.payload() {
            println!("Lidar Payload: {payload:?}");
        }
    }

    #[test]
    fn test_process_point_times() {
        let ctx = CuContext::new_with_clock();
        let mut config = ComponentConfig::new();
        config.set("socket_addr", "127.0.0.1:0".to_string());
        let mut xt32 = Xt32::new(Some(&config), ()).unwrap();
        let xt32_addr = xt32.socket.local_addr().unwrap().as_socket().unwrap();

        let data = crate::parser::tests::xt32_payload();
        assert_eq!(data.len(), size_of::<Packet>() + 4);
        let packet = parser::parse_packet(data).unwrap();
        // UTC time in the tail of that packet.
        let packet_utc = "2024-09-17T15:47:12.684855Z".parse::<Timestamp>().unwrap();
        xt32.reftime = (packet_utc, CuTime::from_secs(1));
        let block_ts = packet.block_ts(&xt32.reftime).unwrap();

        let sender = std::net::UdpSocket::bind("127.0.0.1:0").unwrap();
        sender.send_to(data, xt32_addr).unwrap();

        let mut new_msg = CuMsg::<LidarCuMsgPayload>::new(None);
        for _ in 0..1000 {
            xt32.process(&ctx, &mut new_msg).unwrap();
            if new_msg.payload().is_some() {
                break;
            }
            std::thread::sleep(std::time::Duration::from_millis(1));
        }
        let payload = new_msg.payload().expect("No packet received");

        assert_eq!(payload.len(), 8 * 32);
        for (block, block_t) in block_ts.iter().enumerate() {
            for channel in 1..=32u64 {
                let expected = *block_t + CuDuration::from_nanos(1_512 * (channel - 1) + 280);
                let index = block * 32 + channel as usize - 1;
                assert_eq!(
                    payload.tov[index], expected,
                    "block {block} channel {channel}"
                );
            }
        }
        assert_eq!(
            new_msg.tov,
            Tov::Range(CuTimeRange {
                start: payload.tov[0],
                end: payload.tov[payload.len() - 1],
            })
        );
    }
}
