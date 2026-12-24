//! Each subscriber observes a local view of the group. No Copper envelope travels on the wire.
use super::cu_error_map;
use cu29::prelude::*;
use serde::Deserialize;
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::{Arc, Mutex, TryLockError};
use zenoh::sample::{Sample, SampleKind};
use zenoh::{Session, Wait};

#[derive(Debug, Clone, Copy, PartialEq, Eq, Deserialize)]
#[serde(rename_all = "snake_case")]
pub(super) enum Role {
    Participant,
    Observer,
}

#[derive(Default)]
struct Snapshots<const BYTES: usize> {
    current: CuMembership<BYTES>,
    published: Option<CuMembership<BYTES>>,
}

struct View<const BYTES: usize> {
    snapshots: Mutex<Snapshots<BYTES>>,
    dirty: AtomicBool,
}

impl<const BYTES: usize> View<BYTES> {
    fn new() -> Self {
        let snapshots = Mutex::default();
        // macOS allocates the native mutex on first lock. Do that before the first tick.
        drop(snapshots.lock().unwrap_or_else(|e| e.into_inner()));
        Self {
            snapshots,
            // Publish the initial view even when no tokens are visible.
            dirty: AtomicBool::new(true),
        }
    }

    fn observe(&self, sample: Sample) {
        let Some(id) = sample
            .key_expr()
            .as_str()
            .rsplit('/')
            .next()
            .and_then(|id| id.parse().ok())
        else {
            return;
        };
        self.set(id, sample.kind() == SampleKind::Put);
    }

    fn set(&self, id: u32, present: bool) {
        let mut snapshots = self.snapshots.lock().unwrap_or_else(|e| e.into_inner());
        if snapshots.current.set(id, present) {
            self.dirty.store(true, Ordering::Release);
        }
    }

    fn publish(&self, msg: &mut CuMsg<CuMembership<BYTES>>) -> CuResult<bool> {
        msg.clear_payload();
        msg.metadata.clear_origin();
        if !self.dirty.load(Ordering::Acquire) {
            return Ok(false);
        }
        // Never wait on a Zenoh callback. A concurrent change stays dirty for the next tick.
        let mut snapshots = match self.snapshots.try_lock() {
            Ok(guard) => guard,
            Err(TryLockError::WouldBlock) => return Ok(false),
            Err(TryLockError::Poisoned(_)) => {
                return Err("ZenohBridge: poisoned membership view".into());
            }
        };
        self.dirty.store(false, Ordering::Release);
        if snapshots.published.as_ref() == Some(&snapshots.current) {
            return Ok(false);
        }
        msg.set_payload(snapshots.current);
        snapshots.published = Some(snapshots.current);
        Ok(true)
    }
}

pub(super) struct Membership<const BYTES: usize> {
    token: Option<zenoh::liveliness::LivelinessToken>,
    subscriber: zenoh::pubsub::Subscriber<()>,
    view: Arc<View<BYTES>>,
}

impl<const BYTES: usize> Membership<BYTES> {
    pub(super) fn start(
        tx: &Session,
        rx: &Session,
        prefix: &str,
        id: u32,
        role: Role,
    ) -> CuResult<Self> {
        if BYTES == 0
            || (role == Role::Participant && id as usize >= CuMembership::<BYTES>::CAPACITY)
        {
            return Err("ZenohBridge: membership bitmap is too small for this participant".into());
        }
        let view = Arc::new(View::new());
        let callback = Arc::clone(&view);
        let subscriber = rx
            .liveliness()
            .declare_subscriber(format!("{prefix}/*"))
            .history(true)
            .callback(move |sample| callback.observe(sample))
            .wait()
            .map_err(cu_error_map("ZenohBridge: failed to watch liveliness"))?;
        let token = match role {
            Role::Participant => Some(
                tx.liveliness()
                    .declare_token(format!("{prefix}/{id}"))
                    .wait()
                    .map_err(cu_error_map("ZenohBridge: failed to advertise liveliness"))?,
            ),
            Role::Observer => None,
        };
        Ok(Self {
            token,
            subscriber,
            view,
        })
    }

    pub(super) fn receive<P: CuMsgPayload>(
        &self,
        ctx: &CuContext,
        msg: &mut CuMsg<P>,
    ) -> CuResult<bool> {
        let changed = self.view.publish(msg.downcast_mut()?)?;
        if changed {
            msg.tov = Tov::Time(ctx.now());
        }
        Ok(changed)
    }

    pub(super) fn stop(self) -> CuResult<()> {
        if let Some(token) = self.token {
            token
                .undeclare()
                .wait()
                .map_err(cu_error_map("ZenohBridge: failed to withdraw liveliness"))?;
        }
        self.subscriber
            .undeclare()
            .wait()
            .map_err(cu_error_map("ZenohBridge: failed to stop liveliness watch"))
    }
}

#[cfg(test)]
mod tests {
    use super::super::ZenohBridge;
    use super::*;
    use cu29::cubridge::{BridgeChannelConfig, CuBridge};

    rx_channels! { struct Rx : RxId { members => CuMembership = "fleet/live", } }
    type Bridge = ZenohBridge<CuNoBridgeChannels, Rx>;

    fn bridge(role: &str) -> CuResult<Bridge> {
        let mut cfg = ComponentConfig::default();
        cfg.set("membership", role.to_owned());
        let channel = BridgeChannelConfig::from_static(&Rx::MEMBERS, None, Some(cfg));
        Bridge::new(None, &[], &[channel], ())
    }

    #[test]
    fn history_join_and_stop_reach_the_graph_on_a_shared_session() {
        let cfg = zenoh::Config::from_json5(
            r#"{scouting:{multicast:{enabled:false}},listen:{endpoints:["tcp/127.0.0.1:0"]}}"#,
        )
        .unwrap();
        let session = zenoh::open(cfg).wait().unwrap();
        assert!(bridge("unknown").is_err());
        assert!(
            Membership::<1>::start(&session, &session, "fleet/live", 8, Role::Participant).is_err()
        );
        let start = |id, role| {
            let ctx = CuContext::builder(RobotClock::new())
                .instance_id(id)
                .build();
            let mut bridge = bridge(role).unwrap();
            bridge.set_shared_sessions(&session, &session).unwrap();
            bridge.start(&ctx).unwrap();
            (ctx, bridge)
        };
        let (a, mut first) = start(7, "participant");
        let (ctx, mut observer) = start(1, "observer");
        let mut msg = CuMsg::default();
        let mut expect = |ids: &[u32]| {
            let deadline = std::time::Instant::now() + std::time::Duration::from_secs(3);
            loop {
                observer.receive(&ctx, &Rx::MEMBERS, &mut msg).unwrap();
                if msg
                    .payload()
                    .is_some_and(|view| view.members().eq(ids.iter().copied()))
                {
                    assert!(msg.metadata.origin.is_none());
                    assert!(matches!(msg.tov, Tov::Time(_)));
                    break;
                }
                assert!(std::time::Instant::now() < deadline, "expected {ids:?}");
                std::thread::yield_now();
            }
        };
        expect(&[7]);
        let (b, mut second) = start(42, "participant");
        expect(&[7, 42]);
        first.stop(&a).unwrap();
        expect(&[42]);
        second.stop(&b).unwrap();
        expect(&[]);
        observer.stop(&ctx).unwrap();
        assert!(!session.is_closed());
    }

    #[test]
    fn publishes_only_net_changes_including_empty_without_allocating() {
        let view = View::<128>::new();
        let mut msg = CuMsg::default();
        msg.metadata.set_origin(CuMsgOrigin {
            subsystem_code: 2,
            instance_id: 7,
            cl_id: 1,
        });
        let allocations = cu29::monitoring::ScopedAllocCounter::new();
        assert!(view.publish(&mut msg).unwrap());
        assert_eq!(msg.payload().unwrap().count(), 0);
        assert!(msg.metadata.origin.is_none());
        assert!(!view.publish(&mut msg).unwrap());
        assert!(msg.payload().is_none());
        for id in 0..1024 {
            view.set(id, true);
            view.set(id, false);
        }
        assert!(!view.publish(&mut msg).unwrap());
        view.set(1023, true);
        view.set(1024, true);
        assert!(view.publish(&mut msg).unwrap());
        assert!(msg.payload().unwrap().members().eq([1023]));
        view.set(1023, true);
        assert!(!view.publish(&mut msg).unwrap());
        assert!(msg.payload().is_none());
        view.set(1023, false);
        assert!(view.publish(&mut msg).unwrap());
        assert_eq!(msg.payload().unwrap().count(), 0);
        assert_eq!(allocations.allocated(), 0);
    }

    #[test]
    fn contention_defers_a_complete_snapshot() {
        let view = View::<32>::new();
        view.set(42, true);
        let mut msg = CuMsg::default();
        let guard = view.snapshots.lock().unwrap();
        assert!(!view.publish(&mut msg).unwrap());
        drop(guard);
        assert!(view.publish(&mut msg).unwrap());
        assert!(msg.payload().unwrap().members().eq([42]));
    }
}
