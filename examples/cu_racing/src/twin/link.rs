//! The only connection between the driving graph and the ground station.
use crate::lidar::{RACE, RaceData, SURVEY, SurveyData};
use cu29::curuntime::{RuntimeLifecycleEvent, RuntimeLifecycleRecord};
use cu29::logstream::{
    self as stream, CuStreamRx, CuStreamTx, FiniteObjectEncoder, SenderCore, SessionRouter,
    StreamIdentity, capture::CaptureDataSet,
};
use cu29::prelude::{CuResult, CuTime, SectionContext};
use cu29_logstream_udp::{CuUdpLogStreamConfig, CuUdpLogStreamRx, CuUdpLogStreamTx};
use std::net::{Ipv4Addr, SocketAddr};

// A race checkpoint can carry a full closed-lap reference.
const RACE_RECORD_BYTES: usize = 128 * 1024;
const SURVEY_RECORD_BYTES: usize = 8192;

#[derive(bevy::prelude::Resource)]
pub struct Destination(pub SocketAddr);

struct Session {
    sender: SenderCore,
    events: FiniteObjectEncoder,
}

impl Session {
    fn new<P: CaptureDataSet>(run_id: u64, mission_index: u32) -> stream::Result<Self> {
        let plan = stream::LogStreamPlan {
            feedback: None,
            destination_id: "twin".into(),
            mtu_bytes: 1200,
            symbol_size: 1128,
            bitrate_bps: 20_000_000,
            memory_budget_kib: 2048,
            max_latency_ms: 100,
            burst_packets: if mission_index == RACE { 160 } else { 16 },
            continuous: stream::ResolvedContinuousFec {
                field: stream::ResolvedRlcField::Gf256,
                window_symbols: 32,
                repair_every_source_symbols: 4,
                repair_density: 15,
            },
            objects: stream::ResolvedObjectFec {
                max_object_bytes: 16384,
                repair_symbols_per_block: 2,
            },
            recovery_interval: 250,
            metadata_repeat_secs: 1,
            max_record_bytes: if mission_index == RACE {
                RACE_RECORD_BYTES as u64
            } else {
                SURVEY_RECORD_BYTES as u64
            },
        };
        let config = plan.sender_config(
            StreamIdentity {
                session_id: stream::new_session_id(),
                sender_id: 0,
            },
            P::stream_schema(),
            SectionContext {
                run_id,
                mission_index,
                instance_id: 0,
            },
        )?;
        Ok(Self {
            events: FiniteObjectEncoder::new(config.recovery.finite)?,
            sender: SenderCore::new(config, CuTime::from_nanos(0), 0)?,
        })
    }
}

pub struct Publisher {
    udp: CuUdpLogStreamTx,
    survey: Session,
    race: Session,
    racing: bool,
    failed: bool,
    capture_buffer: Vec<u8>,
}

impl Publisher {
    pub fn new(peer: SocketAddr) -> CuResult<Self> {
        let mut config = CuUdpLogStreamConfig::new(SocketAddr::new(
            if peer.is_ipv4() {
                Ipv4Addr::UNSPECIFIED.into()
            } else {
                std::net::Ipv6Addr::UNSPECIFIED.into()
            },
            0,
        ));
        config.remote_addr = Some(peer);
        let (tx, _) = config.open()?;
        let run = u64::from_le_bytes(stream::new_session_id()[..8].try_into().unwrap());
        Ok(Self {
            udp: tx.ok_or("missing telemetry peer")?,
            survey: Session::new::<SurveyData>(run, SURVEY).map_err(|e| e.to_string())?,
            race: Session::new::<RaceData>(run, RACE).map_err(|e| e.to_string())?,
            racing: false,
            failed: false,
            capture_buffer: vec![0; RACE_RECORD_BYTES],
        })
    }

    // A disconnected viewer must never abort a control iteration.
    fn transmit(
        &mut self,
        f: impl FnOnce(&mut Session, &mut CuUdpLogStreamTx, &mut [u8]) -> stream::Result<()>,
    ) {
        if self.failed {
            return;
        }
        let session = if self.racing {
            &mut self.race
        } else {
            &mut self.survey
        };
        if let Err(e) = f(session, &mut self.udp, &mut self.capture_buffer) {
            self.failed = true;
            eprintln!("Twin telemetry stopped: {e}");
        }
    }

    pub fn lifecycle(&mut self, mission: &str, record: &RuntimeLifecycleRecord) {
        self.racing = mission == "race";
        self.transmit(|session, udp, _| {
            session.sender.poll(record.timestamp, udp)?;
            let id = match record.event {
                RuntimeLifecycleEvent::MissionStarted => 0,
                RuntimeLifecycleEvent::MissionStopped { .. } => 1,
                _ => return Ok(()),
            };
            let bytes = bincode::encode_to_vec(record, bincode::config::standard())
                .map_err(|e| stream::Error::Codec(e.to_string()))?;
            let framed = stream::encode_record(stream::RecordKind::Lifecycle, id, &bytes)?;
            session.events.push_record_with(&framed, |packet| {
                udp.try_send(packet)
                    .map_err(|_| stream::Error::Transport("lifecycle datagram failed"))
            })?;
            Ok(())
        })
    }

    pub fn capture<P: CaptureDataSet>(&mut self, now: CuTime, list: &cu29::prelude::CopperList<P>) {
        self.transmit(|session, udp, bytes| {
            let n = stream::capture::encode_capture_record_into(list, bytes)?;
            session.sender.accept_record(&bytes[..n], now)?;
            session.sender.poll(now, udp)?;
            Ok(())
        })
    }
}

type Router = SessionRouter<1128, 64, 64>;
pub(super) struct Link {
    udp: CuUdpLogStreamRx,
    router: Router,
}

impl Link {
    pub fn bind(addr: SocketAddr) -> CuResult<Self> {
        let mut config = CuUdpLogStreamConfig::new(addr);
        config.recv_buffer_bytes = Some(4 * 1024 * 1024);
        let (_, udp) = config.open()?;
        Ok(Self {
            udp,
            router: Self::router(),
        })
    }
    fn router() -> Router {
        Router::new(stream::SessionRouterLimits {
            max_sessions: 2,
            max_record_bytes: RACE_RECORD_BYTES,
            ..Default::default()
        })
        .expect("valid receiver limits")
    }
    pub fn address(&self) -> SocketAddr {
        self.udp.local_addr().expect("bound socket")
    }
    pub fn drain(&mut self, viewer: &mut super::Receiver) -> Result<(), String> {
        let mut packet = [0; 1200];
        for _ in 0..1024 {
            let Some(n) = self
                .udp
                .try_recv(&mut packet)
                .map_err(|e| format!("{e:?}"))?
            else {
                break;
            };
            self.receive(&packet[..n], viewer)?;
        }
        Ok(())
    }

    fn receive(&mut self, bytes: &[u8], viewer: &mut super::Receiver) -> Result<(), String> {
        let mut result = self.router.receive_datagram(bytes, |e| viewer.receive(e));
        if matches!(
            result,
            Err(stream::ReceiveError::Stream(
                stream::Error::TooManySessions { .. }
            ))
        ) {
            // Each restart creates a fresh pair. Retire the two completed
            // decoders and retain the first datagram of the new session.
            self.router = Self::router();
            result = self.router.receive_datagram(bytes, |e| viewer.receive(e));
        }
        result.map_err(|e| format!("{e:?}"))?;
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::twin::Receiver;

    // Run the sender in another address space. Force RaptorQ recovery for
    // metadata and both lifecycle events, and RLC recovery for sensor data.
    #[test]
    fn remote_twin_recovers_lost_telemetry() {
        const PORT: &str = "CU_RACING_TEST_RECEIVER_PORT";
        if let Ok(port) = std::env::var(PORT) {
            let tx =
                Publisher::new((Ipv4Addr::LOCALHOST, port.parse::<u16>().unwrap()).into()).unwrap();
            let mut sensors = crate::lidar::Sensors::new(
                bevy::prelude::Vec3::ZERO,
                std::sync::Arc::new(std::sync::Mutex::new(cu29::prelude::NoopLogger::new())),
                Some(tx),
            )
            .unwrap();
            for _ in 0..12 {
                sensors
                    .tick(
                        None,
                        cu_vesc::Feedback {
                            accel_g: [0., 0., 1.],
                            ..Default::default()
                        },
                    )
                    .unwrap();
            }
            return;
        }
        let mut link = Link::bind((Ipv4Addr::LOCALHOST, 0).into()).unwrap();
        let mut viewer = Receiver::default();
        for _ in 0..3 {
            let status = std::process::Command::new(std::env::current_exe().unwrap())
                .args([
                    "--exact",
                    "twin::link::tests::remote_twin_recovers_lost_telemetry",
                ])
                .env(PORT, link.address().port().to_string())
                .status()
                .unwrap();
            assert!(status.success());
            let previous = viewer.identity;
            let mut lost_manifest = false;
            let mut lost_capture = false;
            let mut lost_events = 0;
            let mut packet = [0; 1200];
            while let Some(n) = link.udp.try_recv(&mut packet).unwrap() {
                let bytes = &packet[..n];
                let header = stream::WirePacketRef::decode(bytes).unwrap().header;
                if header.symbol_kind == stream::FecSymbolKind::Source {
                    match header.record_kind {
                        stream::RecordKind::Manifest if !lost_manifest => {
                            lost_manifest = true;
                            continue;
                        }
                        stream::RecordKind::CopperList if !lost_capture => {
                            lost_capture = true;
                            continue;
                        }
                        stream::RecordKind::Lifecycle => {
                            lost_events += 1;
                            continue;
                        }
                        _ => {}
                    }
                }
                link.receive(bytes, &mut viewer).unwrap();
            }
            assert!(lost_manifest && lost_capture);
            assert_eq!(lost_events, 2);
            assert_ne!(viewer.identity, previous);
            assert_eq!(viewer.next_list, 12);
            assert_eq!(
                viewer.events,
                [("Survey started", 0), ("Survey stopped", 48)]
            );
        }
    }
}
