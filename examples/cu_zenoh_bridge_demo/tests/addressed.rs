//! Exercise generated addressing and batched graph receives over one local session.
use cu29::prelude::*;
use zenoh::Wait;

tx_channels! { updates_tx => u32 }
rx_channels! { updates_rx => u32 }
type Bridge = cu_zenoh_bridge::ZenohBridge<TxChannels, RxChannels>;
type Incoming = CuRxBatch<u32, 2>;
type Outgoing = CuTxBatch<u32, 3, 1>;

#[copper_runtime(config = "tests/fleet.ron", subsystem = "robot")]
struct Robot {}

#[derive(Default, Reflect)]
pub struct Peer {
    seen: Vec<(u32, u32)>,
    sent: bool,
}
impl Freezable for Peer {}

impl CuTask for Peer {
    type Resources<'r> = ();
    type Input<'m> = input_msg!(Incoming);
    type Output<'m> = output_msg!(Outgoing);
    fn new(_: Option<&ComponentConfig>, _: ()) -> CuResult<Self> {
        Ok(Self::default())
    }
    fn process(
        &mut self,
        ctx: &CuContext,
        input: &Self::Input<'_>,
        output: &mut Self::Output<'_>,
    ) -> CuResult<()> {
        if let Some(samples) = input.payload() {
            for sample in &samples.0 {
                let origin = sample.metadata.origin.as_ref().unwrap();
                assert_eq!(origin.subsystem_code, ctx.subsystem_code());
                assert_eq!(sample.tov, Tov::Time(CuTime::from(123_u64)));
                self.seen
                    .push((origin.instance_id, *sample.payload().unwrap()));
            }
        }
        output.clear_payload();
        if !self.sent && ctx.instance_id() != 1 {
            self.sent = true;
            output.tov = Tov::Time(CuTime::from(123_u64));
            let batch = output.payload_mut().get_or_insert_default();
            batch.send_to(CuRecipients::One(1), 11)?;
            batch.send_to(CuRecipients::All, 33)?;
            let mut subset = CuMembership::<1>::default();
            subset.set(1, true);
            subset.set(2, true);
            batch.send_to(&subset, 22)?;
            assert!(batch.send_to(0, 44).is_err());
        }
        Ok(())
    }
}

// Both graph builders initialize the same process-wide logger.
static START: std::sync::Mutex<()> = std::sync::Mutex::new(());

fn local_session() -> zenoh::Session {
    let cfg = zenoh::Config::from_json5(
        r#"{scouting:{multicast:{enabled:false}},listen:{endpoints:["tcp/127.0.0.1:0"]}}"#,
    )
    .unwrap();
    zenoh::open(cfg).wait().unwrap()
}

#[test]
fn addressed_graph_preserves_per_sample_origin_order_and_backlog() {
    let session = local_session();
    let guard = START.lock().unwrap();
    let [mut a, mut b, mut c] = [0, 1, 2].map(|id| {
        let mut app = Robot::builder().with_instance_id(id).build().unwrap();
        app.inner_mut()
            .copper_runtime_mut()
            .bridges
            .0
            .set_shared_sessions(&session, &session)
            .unwrap();
        app.start().unwrap()
    });
    drop(guard);
    a.run_one_iteration().unwrap();
    c.run_one_iteration().unwrap();
    b.run_one_iteration().unwrap();
    assert_eq!(b.inner().tasks().0.seen, [(0, 11), (0, 33)]);
    b.run_one_iteration().unwrap();
    b.run_one_iteration().unwrap();
    assert_eq!(
        b.inner().tasks().0.seen,
        [(0, 11), (0, 33), (0, 22), (2, 11), (2, 33), (2, 22)]
    );
    a.run_one_iteration().unwrap();
    c.run_one_iteration().unwrap();
    assert_eq!(a.inner().tasks().0.seen, [(0, 33), (2, 33)]);
    c.run_one_iteration().unwrap();
    assert_eq!(
        c.inner().tasks().0.seen,
        [(0, 33), (0, 22), (2, 33), (2, 22)]
    );
}

#[test]
fn replay_visits_both_senders_after_copperlist_round_trip() {
    let mut data = default::CuStampedDataSet::default();
    let mut samples = Incoming::default();
    for instance_id in [0, 2] {
        let mut sample = CuMsg::new(Some(9));
        sample.metadata.set_origin(CuMsgOrigin {
            subsystem_code: 3,
            instance_id,
            cl_id: 42,
        });
        samples.0.push(sample);
    }
    data.0.0.set_payload(samples);
    let cfg = bincode::config::standard();
    let bytes = bincode::encode_to_vec(&data, cfg).unwrap();
    let (restored, _): (default::CuStampedDataSet, _) =
        bincode::decode_from_slice(&bytes, cfg).unwrap();
    let mut origins = Vec::new();
    restored.visit_batch_origins(&mut |o| origins.push((o.subsystem_code, o.instance_id, o.cl_id)));
    assert_eq!(origins, [(3, 0, 42), (3, 2, 42)]);
    let mut indexed = Vec::new();
    restored.visit_batch_samples(&mut |output, index, origin| {
        indexed.push((output, index, origin.unwrap().instance_id));
    });
    assert_eq!(indexed, [(0, 0, 0), (0, 1, 2)]);
}

#[test]
fn index_decode_replaces_batches_and_metadata() {
    use bincode::de::{DecoderImpl, read::SliceReader};

    let cfg = bincode::config::standard();
    let mut data = default::CuStampedDataSet::default();
    let mut scratch = default::CuStampedDataSet::default();
    for len in [Some(2), Some(1), Some(0), None, Some(1)] {
        let msg = &mut data.0.0;
        msg.tov = Tov::default();
        msg.clear_payload();
        if let Some(len) = len {
            msg.tov = Tov::Time(CuTime::from_nanos(len));
            let mut batch = Incoming::default();
            for id in 0..len {
                let mut sample = CuMsg::new(Some(id as u32));
                sample.metadata.set_origin(CuMsgOrigin {
                    subsystem_code: 1,
                    instance_id: 2,
                    cl_id: id,
                });
                batch.0.push(sample);
            }
            msg.set_payload(batch);
        }
        let bytes = bincode::encode_to_vec(&data, cfg).unwrap();
        let mut decoder = DecoderImpl::new(SliceReader::new(&bytes), cfg, ());
        let Some(refill) = default::CuStampedDataSet::index_decoder() else {
            // The flat encoding uses the standard decoder.
            return;
        };
        refill(&mut scratch, &mut decoder).unwrap();
        assert_eq!(bincode::encode_to_vec(&scratch, cfg).unwrap(), bytes);
    }
}

mod simulation {
    use super::local_session;
    use cu29::prelude::*;

    #[copper_runtime(config = "tests/fleet.ron", subsystem = "robot", sim_mode = true)]
    struct SimRobot {}

    fn runtime(_: default::SimStep<'_>) -> SimOverride {
        SimOverride::ExecuteByRuntime
    }

    #[test]
    fn post_receive_handles_quiet_ticks_and_skips_replayed_batches() {
        let session = local_session();
        let guard = super::START.lock().unwrap();
        let mut robot = SimRobot::builder()
            .with_instance_id(1)
            .with_sim_callback(&mut runtime)
            .build()
            .unwrap()
            .into_inner();
        robot
            .copper_runtime_mut()
            .bridges
            .0
            .set_shared_sessions(&session, &session)
            .unwrap();
        let mut app = cu29::app::CuSimAppLifecycle::<NoopSectionStorage, NoopLogger, _>::new(robot)
            .start(&mut runtime)
            .unwrap();
        drop(guard);
        let mut received = 0;
        for replay in [false, true] {
            app.run_one_iteration(&mut |step| match step {
                default::SimStep::LinkRxUpdatesRx { msg, .. } if replay => {
                    msg.clear_payload();
                    SimOverride::ExecutedBySim
                }
                default::SimStep::LinkRxUpdatesRxReceived(msg) => {
                    assert!(msg.payload().is_none());
                    received += 1;
                    let mut delayed = CuMsg::new(Some(33));
                    delayed.metadata.set_origin(CuMsgOrigin {
                        subsystem_code: SimRobot::subsystem().code(),
                        instance_id: 0,
                        cl_id: 42,
                    });
                    delayed.tov = Tov::Time(CuTime::from(123_u64));
                    msg.payload_mut().get_or_insert_default().0.push(delayed);
                    SimOverride::ExecutedBySim
                }
                _ => SimOverride::ExecuteByRuntime,
            })
            .unwrap();
        }
        assert_eq!(received, 1);
        assert_eq!(app.inner().tasks().0.seen, [(0, 33)]);
    }
}
