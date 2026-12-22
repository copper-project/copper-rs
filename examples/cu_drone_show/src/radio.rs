//! One shared half-duplex slot every 100 ms of simulation time.
//! Only the fleet status travels downstream. CUOP replies reference its frame.
#[cfg(test)]
use super::flight::Light;
use super::{COUNT, Cue, Drone, Fleet, Show, epoch::Network, flight::HZ};
use bevy::prelude::*;
use cu29::{bincode, clock::CuTime, prelude::Latest, teleops::Admissions};
use std::{io, net::UdpSocket, time::SystemTime};

pub const SIM: &str = "127.0.0.1:17441";
pub const TUI: &str = "127.0.0.1:17442";
pub const MTU: usize = 96;
pub const STATUS_MTU: usize = 768;
pub type Mask = [u8; COUNT.div_ceil(8)];

pub fn contains(mask: &Mask, id: usize) -> bool {
    mask[id / 8] & (1 << (id % 8)) != 0
}

#[allow(dead_code)]
#[derive(cu29::prelude::Teleops)]
pub struct Controls {
    pub disable: Latest<Mask>,
    pub cue: Latest<(Cue, u64)>,
}

#[derive(Clone, Copy, Default, Debug, PartialEq, Eq)]
pub struct Request {
    pub disable: Mask,
    /// Cue and the plan epoch seen by the operator.
    pub cue: Option<(Cue, u64)>,
}

#[derive(bincode::Encode, bincode::Decode, Clone, Copy)]
#[bincode(crate = "cu29::bincode")]
pub struct Colors {
    pub rgb: [[u8; 3]; COUNT],
    pub disabled: Mask,
    pub armed: Mask,
    pub stale: Mask,
}
impl Default for Colors {
    fn default() -> Self {
        Self {
            rgb: [[0; 3]; COUNT],
            disabled: Mask::default(),
            armed: Mask::default(),
            stale: [255; COUNT.div_ceil(8)],
        }
    }
}

#[derive(bincode::Encode, bincode::Decode, Clone, Copy, Default)]
#[bincode(crate = "cu29::bincode")]
pub struct Status {
    pub session: [u8; 16],
    pub frame: u64,
    pub epoch: u64,
    pub lights: Colors,
    pub cue: Cue,
    pub healed: bool,
    pub matching: u8,
    pub changed: u8,
    pub conflict: bool,
    pub leader: Option<u8>,
    pub term: u64,
}

impl Status {
    pub fn launching(&self) -> bool {
        self.cue == Cue::Cube
            && (0..COUNT)
                .any(|id| !contains(&self.lights.disabled, id) && !contains(&self.lights.armed, id))
    }

    pub fn light(&self, id: usize) -> [u8; 3] {
        self.lights.rgb[id]
    }

    pub fn disabled(&self) -> Mask {
        self.lights.disabled
    }
}

pub fn endpoint(local: &str, peer: &str) -> io::Result<UdpSocket> {
    let socket = UdpSocket::bind(local)?;
    socket.connect(peer)?;
    socket.set_nonblocking(true)?;
    Ok(socket)
}

#[derive(Resource)]
pub struct Radio {
    socket: UdpSocket,
    admissions: Admissions<controls::Publishers, MTU>,
    inbox: controls::Inboxes,
    session: [u8; 16],
}

impl Radio {
    pub fn open() -> io::Result<Self> {
        Ok(Self::new(endpoint(SIM, TUI)?))
    }

    fn new(socket: UdpSocket) -> Self {
        let session = SystemTime::now()
            .duration_since(SystemTime::UNIX_EPOCH)
            .unwrap()
            .as_nanos()
            .to_be_bytes();
        let (publish, inbox) = Controls::inboxes().expect("valid teleops schema");
        Self {
            socket,
            session,
            admissions: Admissions::new(publish, session),
            inbox,
        }
    }

    fn receive(&mut self, frame: u64) -> Request {
        let mut packet = [0; MTU + 1];
        for _ in 0..8 {
            let Ok(n) = self.socket.recv(&mut packet) else {
                break;
            };
            let _ = self.admissions.receive(&packet[..n], |seen| {
                (seen > 0 && seen <= frame && frame - seen < 5)
                    .then(|| CuTime::from_millis(seen * 100))
            });
        }
        Request {
            disable: self
                .inbox
                .disable
                .take(frame, 4)
                .map(|v| v.2)
                .unwrap_or_default(),
            cue: self.inbox.cue.take(frame, 4).map(|v| v.2),
        }
    }

    fn broadcast(&self, frame: u64, telemetry: &Status) {
        let status = Status {
            session: self.session,
            frame,
            ..*telemetry
        };
        let mut packet = [0; STATUS_MTU];
        let n = bincode::encode_into_slice(status, &mut packet, bincode::config::standard())
            .expect("status fits radio slot");
        // The console is optional. UDP can report an unreachable peer between sessions.
        let _ = self.socket.send(&packet[..n]);
    }
}

impl Request {
    pub fn apply(self, network: &mut Network, show: &mut Show, fleet: &mut Fleet) {
        if self.disable != Mask::default() {
            fleet.inject_failure(self.disable, show);
        }
        network.request(self.cue);
    }
}

pub fn exchange(
    mut radio: ResMut<Radio>,
    mut show: ResMut<Show>,
    mut network: NonSendMut<Network>,
    mut fleet: NonSendMut<Fleet>,
    mut commands: Commands,
    drones: Query<(Entity, &Drone), Without<super::scene::Falling>>,
) {
    let tick = fleet.tick + 1;
    let period = u64::from(HZ / 10);
    let request = if tick.is_multiple_of(period) {
        let frame = tick / period;
        radio.receive(frame - 1)
    } else {
        Request::default()
    };
    request.apply(&mut network, &mut show, &mut fleet);
    if request.disable != Mask::default() {
        for (entity, drone) in &drones {
            if fleet.tracks[drone.0].is_none() {
                commands
                    .entity(entity)
                    .insert(super::scene::Falling::default());
            }
        }
    }
}

// The console sees only delivered samples.
pub fn publish(
    radio: Res<Radio>,
    mut network: NonSendMut<Network>,
    fleet: NonSend<Fleet>,
    mut show: ResMut<Show>,
) {
    let tick = fleet.tick;
    let period = u64::from(HZ / 10);
    let Some(status) = network.receive_status() else {
        return;
    };
    show.conflict = status.conflict;
    show.matching = usize::from(status.matching);
    if tick.is_multiple_of(period) {
        radio.broadcast(tick / period, status);
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use cu29::{
        logstream::{CuStreamTx, CuStreamTxError},
        teleops::{ReturnTx, Teleops},
    };

    #[derive(Debug)]
    struct Sender(UdpSocket);
    impl CuStreamTx for Sender {
        fn try_send(&mut self, packet: &[u8]) -> Result<(), CuStreamTxError> {
            self.0.send(packet).unwrap();
            Ok(())
        }
    }

    #[test]
    fn copper_lamps_round_trip_by_drone_id() {
        let (mut fleet, mut net) = crate::tests::test_network();

        let receiver = UdpSocket::bind("127.0.0.1:0").unwrap();
        receiver
            .set_read_timeout(Some(std::time::Duration::from_secs(1)))
            .unwrap();
        let sender = UdpSocket::bind("127.0.0.1:0").unwrap();
        sender.connect(receiver.local_addr().unwrap()).unwrap();
        let radio = Radio::new(sender);
        for track in fleet.tracks.iter_mut().flatten() {
            track.cue = Cue::Helix;
        }
        fleet.load_test_tracks();
        for _ in 0..HZ {
            fleet.refresh_lights().unwrap();
        }
        assert_eq!(fleet.lights[0], Light::VIOLET);
        fleet.tracks.swap(0, 1);
        let mut mask = Mask::default();
        mask[24] = 128;
        let mut show = Show::default();
        fleet.inject_failure(mask, &mut show);
        fleet.inject_failure(mask, &mut show);
        assert_eq!(show.live, COUNT - 1);
        assert!(fleet.controllers[199].is_none());
        fleet.load_test_tracks();
        for _ in 0..HZ / 2 {
            fleet.refresh_lights().unwrap();
        }
        assert_ne!(fleet.lights[0], Light::LIME);
        assert_ne!(fleet.lights[1], Light::VIOLET);
        assert_eq!(fleet.lights[198], Light::WHITE);
        assert_eq!(fleet.lights[199], Light::FAILURE);
        for _ in 1..100 {
            fleet.step(None).unwrap();
            std::thread::sleep(std::time::Duration::from_millis(2));
            let status = net.receive_status().unwrap();
            if contains(&status.disabled(), 199)
                && status.lights.rgb[..199] == fleet.lights.map(Light::srgb)[..199]
            {
                break;
            }
        }
        radio.broadcast(
            u64::MAX,
            &Status {
                term: u64::MAX,
                epoch: u64::MAX,
                leader: Some(42),
                ..*net.receive_status().unwrap()
            },
        );
        let mut bytes = [0; STATUS_MTU + 1];
        let n = receiver.recv(&mut bytes).unwrap();
        assert!(n <= STATUS_MTU);
        let (status, used): (Status, _) =
            bincode::decode_from_slice(&bytes[..n], bincode::config::standard()).unwrap();
        assert_eq!(used, n);
        assert_eq!(status.disabled()[24], 128);
        assert_eq!(status.lights.armed[0], 255);
        assert_eq!(status.lights.armed[24], 127);
        for (id, &light) in fleet.lights[..199].iter().enumerate() {
            assert_eq!(status.light(id), light.srgb());
        }
    }

    #[test]
    fn loopback_rejects_duplicates_stale_frames_and_foreign_sessions() {
        let a = UdpSocket::bind("127.0.0.1:0").unwrap();
        let b = UdpSocket::bind("127.0.0.1:0").unwrap();
        a.connect(b.local_addr().unwrap()).unwrap();
        b.connect(a.local_addr().unwrap()).unwrap();
        a.set_read_timeout(Some(std::time::Duration::from_secs(2)))
            .unwrap();
        let mut radio = Radio::new(a);
        let mask = [1; COUNT.div_ceil(8)];
        let send = |session, frame| {
            let mut op = Controls::operator(
                ReturnTx::<_, MTU>::new(Sender(b.try_clone().unwrap()), session),
                None,
            );
            op.submit(
                frame,
                &mut controls::Update {
                    disable: Some(op.sampler.sample(mask)),
                    cue: Some(op.sampler.sample((Cue::Sphere, 0))),
                },
            )
            .unwrap();
        };
        // UDP delivery can lag send even on loopback. Wait for each datagram
        // without consuming it, then let receive drain the socket as usual.
        let receive = |radio: &mut Radio, frame| {
            radio.socket.set_nonblocking(false).unwrap();
            radio.socket.peek(&mut [0; MTU + 1]).unwrap();
            radio.socket.set_nonblocking(true).unwrap();
            radio.receive(frame)
        };
        send([0; 16], 8);
        assert_eq!(receive(&mut radio, 8), Request::default());
        send(radio.session, 3);
        assert_eq!(receive(&mut radio, 8), Request::default());
        send(radio.session, 8);
        assert_eq!(
            receive(&mut radio, 8),
            Request {
                disable: mask,
                cue: Some((Cue::Sphere, 0)),
            }
        );
        send(radio.session, 8);
        assert_eq!(receive(&mut radio, 9), Request::default());
    }
}
