use velodyne_lidar::types::measurements::Measurement;
use velodyne_lidar::{Config16, Packet};

use cu_sensor_payloads::{PointCloud, PointCloudSoa};
use cu29::prelude::*;
use std::io::ErrorKind;
use std::net::UdpSocket;
use std::time::Duration;

/// Larger than any packet of the sensor, so that an oversized datagram isn't cut to a valid size.
const MAX_DATAGRAM_SIZE: usize = 1500;

#[derive(Reflect)]
#[reflect(from_reflect = false)]
pub struct Vlp16 {
    #[reflect(ignore)]
    velo_config: Config16,
    listen_addr: String,
    #[allow(dead_code)]
    test_mode: bool,
    #[reflect(ignore)]
    socket: Option<UdpSocket>,
}

impl Freezable for Vlp16 {}

impl CuSrcTask for Vlp16 {
    type Resources<'r> = ();
    type Output<'m> = output_msg!(PointCloudSoa<10000>);

    fn new(config: Option<&ComponentConfig>, _resources: Self::Resources<'_>) -> CuResult<Self>
    where
        Self: Sized,
    {
        let config: &ComponentConfig =
            config.ok_or_else(|| CuError::from("Vlp16 requires a config"))?;
        let listen_addr: String = config
            .get::<String>("listen_addr")?
            .unwrap_or("0.0.0.0:2368".to_string());
        let return_type: String = config
            .get::<String>("return_type")?
            .unwrap_or("last".to_string());
        let test_mode: String = config
            .get::<String>("test_mode")?
            .unwrap_or("false".to_string());
        let velo_config = match return_type.as_str() {
            "strongest" => Config16::new_vlp_16_strongest(),
            "last" => Config16::new_vlp_16_last(),
            "dual" => Config16::new_vlp_16_dual(),
            _ => {
                return Err("Invalid return_type for Vlp16.".into());
            }
        };
        Ok(Vlp16 {
            velo_config,
            listen_addr,
            test_mode: test_mode == "true",
            socket: None,
        })
    }

    fn start(&mut self, _ctx: &CuContext) -> CuResult<()> {
        let socket = UdpSocket::bind(&self.listen_addr)
            .map_err(|e| CuError::new_with_cause("Failed to bind the Vlp16 UDP socket", e))?;
        socket
            .set_read_timeout(Some(Duration::from_millis(100)))
            .map_err(|e| CuError::new_with_cause("Failed to set the Vlp16 read timeout", e))?;
        self.socket = Some(socket);
        Ok(())
    }

    fn process(&mut self, _ctx: &CuContext, new_msg: &mut Self::Output<'_>) -> CuResult<()> {
        // No data this cycle, unless a data packet arrives below.
        new_msg.clear_payload();

        let socket = self
            .socket
            .as_ref()
            .ok_or_else(|| CuError::from("Vlp16 is not started"))?;
        let mut buffer = [0u8; MAX_DATAGRAM_SIZE];
        let size = match socket.recv_from(&mut buffer) {
            Ok((size, _peer_addr)) => size,
            // The read timeout: which of the two kinds is returned depends on the platform.
            Err(e) if matches!(e.kind(), ErrorKind::WouldBlock | ErrorKind::TimedOut) => {
                return Ok(());
            }
            Err(e) => return Err(CuError::new_with_cause("IO error on the Vlp16 socket", e)),
        };

        let packet = Packet::from_slice(&buffer[..size])
            .map_err(|_| CuError::from(format!("Unexpected Vlp16 packet of {size} bytes")))?;
        let Ok(packet) = packet.try_into_data() else {
            return Ok(()); // a position packet
        };

        let output = new_msg.payload_mut().insert(PointCloudSoa::default());
        let mut push = |toh: Duration, measurement: &Measurement| {
            // FIXME: Needs to sync the clocks here.
            let [x, y, z] = measurement.xyz.map(|v| v.as_meters() as f32);
            let intensity = measurement.intensity as f32 / 255.0f32;
            output.push(PointCloud::new(toh.into(), x, y, z, intensity, None));
        };
        let config = &self.velo_config;
        if config.return_mode.is_dual() {
            for point in packet.firing_xyz_iter_d16(config).flat_map(|f| f.points) {
                let returns = &point.measurements;
                push(point.toh, &returns.strongest);
                // The sensor repeats the same return if there is only one.
                if returns.last != returns.strongest {
                    push(point.toh, &returns.last);
                }
            }
        } else {
            for point in packet.firing_xyz_iter_s16(config).flat_map(|f| f.points) {
                push(point.toh, &point.measurement);
            }
        }
        Ok(())
    }
    fn stop(&mut self, _ctx: &CuContext) -> CuResult<()> {
        self.socket = None;
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use cu_udp_inject::PcapStreamer;
    use velodyne_lidar::DataPacket;

    const PACKET_SIZE: usize = size_of::<DataPacket>();
    const POINTS_PER_PACKET: usize = 12 * 32;
    const RETURN_MODE_OFFSET: usize = 1204;
    const BLOCK_SIZE: usize = 100;

    type Msg = CuMsg<PointCloudSoa<10000>>;

    fn started_driver(return_type: &str, port: u16) -> (Vlp16, CuContext, String) {
        let ctx = CuContext::new_with_clock();
        let addr = format!("127.0.0.1:{port}");
        let mut config = ComponentConfig::new();
        config.set("listen_addr", addr.clone());
        config.set("return_type", return_type.to_string());
        let mut driver = Vlp16::new(Some(&config), ()).unwrap();
        driver.start(&ctx).unwrap();
        (driver, ctx, addr)
    }

    /// Boxed, because the point cloud is large for the stack of a test thread.
    fn old_message() -> Box<Msg> {
        Box::new(Msg::new(Some(PointCloudSoa::default())))
    }

    /// Sends one datagram and returns the result of one process call, starting from a
    /// message that still holds an old payload.
    fn process_datagram(return_type: &str, port: u16, datagram: &[u8]) -> (CuResult<()>, Box<Msg>) {
        let (mut driver, ctx, addr) = started_driver(return_type, port);
        let sender = UdpSocket::bind("127.0.0.1:0").unwrap();
        sender.send_to(datagram, &addr).unwrap();
        let mut msg = old_message();
        let result = driver.process(&ctx, &mut msg);
        (result, msg)
    }

    /// A valid single return packet: every channel measures 2 m.
    fn packet(first_azimuth: u16) -> Vec<u8> {
        let mut bytes = vec![];
        for block in 0..12u16 {
            bytes.extend([0xff, 0xee]);
            bytes.extend(((first_azimuth + 40 * block) % 36000).to_le_bytes());
            for _ in 0..32 {
                bytes.extend(1000u16.to_le_bytes()); // in units of 2 mm
                bytes.push(51);
            }
        }
        bytes.extend(0u32.to_le_bytes());
        bytes.extend([0x38, 0x22]); // last return, VLP-16
        assert_eq!(bytes.len(), PACKET_SIZE);
        bytes
    }

    fn range(cloud: &PointCloudSoa<10000>, i: usize) -> f32 {
        (cloud.x[i].value.powi(2) + cloud.y[i].value.powi(2) + cloud.z[i].value.powi(2)).sqrt()
    }

    #[test]
    fn vlp16_end_2_end_test() {
        let (mut drv, ctx, addr) = started_driver("last", 2368);
        let mut streamer = PcapStreamer::new("test/VLP_16_Single.pcap", addr);

        // More than one revolution of the sensor.
        let mut received = 0;
        while received < 100 {
            // The capture also has position packets, which the streamer refuses as too short.
            if !streamer.send_next::<PACKET_SIZE>().unwrap_or(false) {
                continue;
            }
            let mut msg = old_message();
            drv.process(&ctx, &mut msg).unwrap();
            let cloud = msg.payload().unwrap();
            assert_eq!(cloud.len, POINTS_PER_PACKET);
            if received == 0 {
                assert_eq!(-0.05115497, cloud.x[0].value);
            }
            received += 1;
        }
        drv.stop(&ctx).unwrap();
    }

    #[test]
    fn every_packet_gives_all_its_points() {
        // In the middle of a revolution, and across its end.
        for azimuth in [9000, 35800] {
            let (result, msg) = process_datagram("last", 23681, &packet(azimuth));
            result.unwrap();
            let cloud = msg.payload().unwrap();
            assert_eq!(cloud.len, POINTS_PER_PACKET);
            assert!((0..cloud.len).all(|i| (range(cloud, i) - 2.0).abs() < 1e-3));
        }
    }

    #[test]
    fn dual_mode_gives_both_returns() {
        let mut bytes = packet(9000);
        bytes[RETURN_MODE_OFFSET] = 0x39;
        // Blocks come in pairs with the same azimuth, one for each return.
        for pair in 0..6 {
            let first = 2 * pair * BLOCK_SIZE;
            bytes.copy_within(first..first + BLOCK_SIZE, first + BLOCK_SIZE);
        }
        // One channel has a second return at 4 m.
        bytes[BLOCK_SIZE + 4..BLOCK_SIZE + 6].copy_from_slice(&2000u16.to_le_bytes());

        let (result, msg) = process_datagram("dual", 23682, &bytes);
        result.unwrap();
        let cloud = msg.payload().unwrap();
        assert_eq!(cloud.len, POINTS_PER_PACKET / 2 + 1);
        assert!((range(cloud, 0) - 2.0).abs() < 1e-3);
        assert!((range(cloud, 1) - 4.0).abs() < 1e-3);
    }

    #[test]
    fn silent_sensor_gives_no_payload() {
        let (mut driver, ctx, _) = started_driver("last", 23683);
        let mut msg = old_message();
        driver.process(&ctx, &mut msg).unwrap();
        assert!(msg.payload().is_none());
    }

    #[test]
    fn unexpected_packet_is_an_error() {
        for size in [10, PACKET_SIZE + 1] {
            let (result, msg) = process_datagram("last", 23684, &vec![0u8; size]);
            assert!(result.is_err());
            assert!(msg.payload().is_none());
        }
    }

    #[test]
    fn busy_port_is_an_error() {
        let (_first, ctx, addr) = started_driver("last", 23685);
        let mut config = ComponentConfig::new();
        config.set("listen_addr", addr);
        let mut second = Vlp16::new(Some(&config), ()).unwrap();
        assert!(second.start(&ctx).is_err());
    }
}
