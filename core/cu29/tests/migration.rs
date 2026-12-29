#![cfg(feature = "std")]

use cu29::cubridge::{BridgeChannel, BridgeChannelConfig, BridgeChannelSet, CuBridge};
use cu29::prelude::*;
use std::sync::atomic::{AtomicBool, AtomicU32, Ordering};

static START_VALUE: AtomicU32 = AtomicU32::new(0);
static FAIL: AtomicBool = AtomicBool::new(false);
static OPENS: AtomicU32 = AtomicU32::new(0);
static CLOSES: AtomicU32 = AtomicU32::new(0);
static BUS_MOVED: AtomicBool = AtomicBool::new(false);

#[derive(Reflect)]
struct Source {
    value: u32,
    stopped: bool,
}

impl Freezable for Source {
    fn migrate(&mut self, next: &mut Self) -> CuResult<()> {
        assert!(self.stopped);
        assert!(BUS_MOVED.load(Ordering::SeqCst));
        if FAIL.load(Ordering::SeqCst) {
            return Err("migration failed".into());
        }
        next.value = self.value + 1;
        Ok(())
    }
}

fn return_state(old: &mut Source, next: &mut Source) -> CuResult<()> {
    assert!(old.stopped);
    next.value = old.value + 10;
    Ok(())
}

impl CuSrcTask for Source {
    type Resources<'r> = ();
    type Output<'m> = output_msg!(u32);
    fn new(_: Option<&ComponentConfig>, _: ()) -> CuResult<Self> {
        Ok(Self {
            value: 1,
            stopped: false,
        })
    }
    fn start(&mut self, _: &CuContext) -> CuResult<()> {
        START_VALUE.store(self.value, Ordering::SeqCst);
        Ok(())
    }
    fn process(&mut self, _: &CuContext, out: &mut Self::Output<'_>) -> CuResult<()> {
        out.set_payload(self.value);
        Ok(())
    }
    fn stop(&mut self, _: &CuContext) -> CuResult<()> {
        self.stopped = true;
        Ok(())
    }
}

tx_channels! { sample => u32 }
rx_channels! { unused => u32 }

#[derive(Reflect)]
struct Bus {
    buffer: Vec<u8>,
}

impl Freezable for Bus {
    fn migrate(&mut self, next: &mut Self) -> CuResult<()> {
        let address = self.buffer.as_ptr();
        next.buffer = core::mem::take(&mut self.buffer);
        assert_eq!(address, next.buffer.as_ptr());
        BUS_MOVED.store(true, Ordering::SeqCst);
        Ok(())
    }
}

impl CuBridge for Bus {
    type Tx = TxChannels;
    type Rx = RxChannels;
    type Resources<'r> = ();
    fn new(
        _: Option<&ComponentConfig>,
        _: &[BridgeChannelConfig<<Self::Tx as BridgeChannelSet>::Id>],
        _: &[BridgeChannelConfig<<Self::Rx as BridgeChannelSet>::Id>],
        _: (),
    ) -> CuResult<Self> {
        Ok(Self { buffer: vec![42] })
    }
    fn start(&mut self, _: &CuContext) -> CuResult<()> {
        OPENS.fetch_add(1, Ordering::SeqCst);
        Ok(())
    }
    fn stop(&mut self, _: &CuContext) -> CuResult<()> {
        assert_eq!(self.buffer, [42]);
        CLOSES.fetch_add(1, Ordering::SeqCst);
        Ok(())
    }
    fn send<'a, T: CuMsgPayload + 'a>(
        &mut self,
        _: &CuContext,
        _: &'static BridgeChannel<TxId, T>,
        _: &CuMsg<T>,
    ) -> CuResult<()> {
        Ok(())
    }
    fn receive<'a, T: CuMsgPayload + 'a>(
        &mut self,
        _: &CuContext,
        _: &'static BridgeChannel<RxId, T>,
        _: &mut CuMsg<T>,
    ) -> CuResult<()> {
        unreachable!()
    }
}

#[copper_runtime(config = "tests/migration.ron")]
struct App {}

#[test]
fn moves_state_before_start_and_releases_failed_transitions() -> CuResult<()> {
    let mut runner = AppRunner::builder().build()?;
    runner.start(AppMission::First)?;
    assert_eq!(START_VALUE.load(Ordering::SeqCst), 1);
    runner.transition_to(AppMission::Second)?;
    assert_eq!(START_VALUE.load(Ordering::SeqCst), 2);
    assert_eq!(OPENS.load(Ordering::SeqCst), 1);
    assert_eq!(CLOSES.load(Ordering::SeqCst), 0);
    runner.transition_to(AppMission::First)?;
    assert_eq!(START_VALUE.load(Ordering::SeqCst), 12);
    FAIL.store(true, Ordering::SeqCst);
    assert!(runner.transition_to(AppMission::Second).is_err());
    assert_eq!(START_VALUE.load(Ordering::SeqCst), 12);
    runner.start(AppMission::First)?;
    runner.transition_to(AppMission::First)?;
    assert_eq!(START_VALUE.load(Ordering::SeqCst), 1);
    runner.stop()?;
    assert_eq!(OPENS.load(Ordering::SeqCst), CLOSES.load(Ordering::SeqCst));
    Ok(())
}

#[test]
fn transition_config_round_trips_and_rejects_ambiguous_moves() -> CuResult<()> {
    let ron = include_str!("migration.ron");
    let config = CuConfig::deserialize_ron(ron)?;
    let round_trip = CuConfig::deserialize_ron(&config.serialize_ron()?)?;
    let transitions = round_trip.mission_transitions();
    assert_eq!(transitions.len(), 2);
    assert_eq!(transitions[0].migrate[0].endpoints(), ("bus", "bus", None));
    assert_eq!(
        transitions[1].migrate[0].endpoints(),
        ("other", "source", Some("return_state"))
    );
    let config = |mapping: &str| {
        format!(
            r#"(
        missions:[(id:"a"),(id:"b")],
        tasks:[(id:"source",type:"Source"),(id:"other",type:"Other"),
            (id:"empty",type:"Empty",kind:stateless_task)],
        transitions:[{mapping}],
    )"#
        )
    };
    for invalid in [
        r#"(from:"a",to:"missing",migrate:["source"])"#,
        r#"(from:"a",to:"b",migrate:["unknown"])"#,
        r#"(from:"a",to:"b",migrate:["source","source"])"#,
        r#"(from:"a",to:"b",migrate:["empty"])"#,
        r#"(from:"a",to:"b",migrate:[(from:"source",to:"other")])"#,
        r#"(from:"a",to:"b",migrate:["source"]),(from:"a",to:"b",migrate:["other"])"#,
    ] {
        assert!(
            CuConfig::deserialize_ron(&config(invalid)).is_err(),
            "{invalid}"
        );
    }
    Ok(())
}
