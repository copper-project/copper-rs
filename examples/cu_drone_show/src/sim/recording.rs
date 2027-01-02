//! Record one local pair, then recompute outputs from both task checkpoints.
use super::*;
use crate::epoch::Command as Request;
use crate::link::Ground;
use cu29::distributed_replay::{Coverage, DistributedReplayPlan, Inventory, Participant};
use zenoh::Wait;

fn replay(
    cl: &default::CuList,
    _: RobotClock,
    _: RobotClockMock,
) -> Box<dyn for<'a> FnMut(default::SimStep<'a>) -> SimOverride + '_> {
    Box::new(move |step| {
        let motor = |msg: &CuMsg<cu_bdshot::EscCommand>,
                     expected: &CuMsg<cu_bdshot::EscCommand>| {
            assert_eq!(
                msg.payload().map(|m| m.throttle),
                expected.payload().map(|m| m.throttle),
                "motor at CL {}",
                cl.id
            );
        };
        match &step {
            default::SimStep::Lamp(CuTaskCallbackState::Process(input, _)) => {
                assert_eq!(input.payload(), cl.msgs.get_lighting_output().payload());
            }
            default::SimStep::ZenohTxColorTx { msg, .. } => {
                let encode = |report: Option<&crate::epoch::Report>| {
                    cu29::bincode::encode_to_vec(report, cu29::bincode::config::standard()).unwrap()
                };
                assert_eq!(
                    encode(msg.payload()),
                    encode(cl.msgs.get_color_output().payload())
                );
            }
            default::SimStep::BdshotTxEsc0Tx { msg, .. } => {
                motor(msg, cl.msgs.get_mixer_0_output())
            }
            default::SimStep::BdshotTxEsc1Tx { msg, .. } => {
                motor(msg, cl.msgs.get_mixer_1_output())
            }
            default::SimStep::BdshotTxEsc2Tx { msg, .. } => {
                motor(msg, cl.msgs.get_mixer_2_output())
            }
            default::SimStep::BdshotTxEsc3Tx { msg, .. } => {
                motor(msg, cl.msgs.get_mixer_3_output())
            }
            _ => {}
        }
        replay_step(step, cl)
    })
}

#[test]
fn recorded_show_restores_participants() -> CuResult<()> {
    with_radio_stack(round_trip)
}

fn with_radio_stack(test: fn() -> CuResult<()>) -> CuResult<()> {
    // Decoding the fixed-capacity radio batches needs a larger test stack.
    std::thread::Builder::new()
        .stack_size(32 * 1024 * 1024)
        .spawn(test)
        .unwrap()
        .join()
        .unwrap()
}

fn round_trip() -> CuResult<()> {
    let dir = tempfile::tempdir().unwrap();
    let session = zenoh::open(crate::epoch::config().unwrap()).wait().unwrap();
    let (clock, mock) = RobotClock::mock();
    let config = read_configuration_str(Controller::original_config(), None)?;
    assert!(config.logging.as_ref().unwrap().enable_task_logging);
    // Keep the full liveliness roster while recording only the pair under test.
    let peers = (1..COUNT)
        .map(|id| controller(id, 42, config.clone(), clock.clone(), &session, None))
        .collect::<CuResult<Vec<_>>>()?;
    let mut drone = controller(0, 42, config, clock.clone(), &session, Some(dir.path()))?;
    let mut ground = Ground::new(clock.clone(), &session, 42, Some(dir.path()))?;
    let body = Body::target(Cue::default(), 0, 0, COUNT);
    drone.discover_roster(body, clock.now(), Instant::now() + Duration::from_secs(3))?;
    let mut track = Some(Track::opening(0));
    for tick in 1..=134 {
        mock.set_value(tick * 1_000_000_000 / u64::from(HZ));
        if tick == 123 {
            ground.broadcast(Request {
                epoch: 1,
                restart: Some(Cue::Cube),
                start_tick: tick,
            })?;
        }
        let sample = Sample {
            body,
            time: clock.now(),
        };
        let iteration = if tick == 124 {
            Iteration::Refresh(track)
        } else {
            Iteration::Flight(&mut track)
        };
        run_drone_iteration(&mut drone, sample, iteration)?;
        ground.poll()?;
    }
    drop(peers);
    mock.set_value(145 * 1_000_000_000 / u64::from(HZ));
    run_drone_iteration(
        &mut drone,
        Sample {
            body,
            time: clock.now(),
        },
        Iteration::Flight(&mut track),
    )?;
    let expected = *ground.poll()?;
    drop(drone);
    drop(ground);

    let plan = DistributedReplayPlan::builder("multi_copper.ron")?
        .discover_logs_under(dir.path())?
        .register::<Controller>("drone")?
        .register::<crate::link::GroundReplay>("ground")?
        .inventory(Inventory::Explicit(vec![
            Participant::new("drone", 0),
            Participant::new("ground", 0),
        ]))
        .build()?;
    assert_eq!(plan.assignments.len(), 2);
    crate::link::check_ground_recording(dir.path(), &session, &expected)?;
    let (clock, mock) = RobotClock::mock();
    let mut app = Controller::builder()
        .with_clock(clock.clone())
        .with_sim_callback(&mut lifecycle)
        .build()?
        .into_inner();
    app.copper_runtime_mut()
        .bridges
        .0
        .set_shared_sessions(&session, &session)?;
    let mut debug = CuDebugSession::<_, _, _, _, NoopSectionStorage, NoopLogger>::from_log(
        &dir.path().join("drone-0.copper"),
        app,
        clock,
        mock,
        replay,
        cu29::simulation::recorded_copperlist_timestamp,
    )?;
    let last = debug.total_entries() - 1;
    let outcome = debug.goto_cl(last as u64)?;
    assert_eq!(outcome.keyframe_culistid, Some(120));
    assert_eq!(outcome.replayed, last - 119);
    debug.goto_cl(0)?;
    debug.goto_cl(119)?;
    Ok(())
}

#[test]
fn records_the_declared_inventory() -> CuResult<()> {
    with_radio_stack(navigate_show)
}

fn navigate_show() -> CuResult<()> {
    let dir = tempfile::tempdir().unwrap();
    let (mut fleet, mut network) = crate::epoch::Network::preview(42, Some(dir.path())).unwrap();
    network.request(Some((Cue::Cube, 0)));
    for _ in 0..5 {
        fleet.step(None)?;
        network.receive_status();
    }
    drop(fleet);
    drop(network);
    #[cfg(feature = "resim")]
    let plan = resim::plan(dir.path())?;
    #[cfg(not(feature = "resim"))]
    let plan = DistributedReplayPlan::builder("multi_copper.ron")?
        .discover_logs_under(dir.path())?
        .register::<Controller>("drone")?
        .register::<crate::link::GroundReplay>("ground")?
        .inventory(Inventory::Declared);
    let mut session = plan.open_debug(Coverage::Strict)?;
    let drone = Participant::new("drone", 42);
    session.goto_cl(&drone, 3)?;
    let frame = session.frontier().unwrap();
    assert_eq!(frame.participants.len(), COUNT + 1);
    let time = frame.participants[&drone].local_time.unwrap();
    session.seek_local_time(&drone, time)?;
    assert_eq!(session.recorded::<default::CuStampedDataSet>(&drone)?.id, 3);
    Ok(())
}

/// Run with `cargo test -r -p cu-drone-show --features resim profile_show_index -- --ignored --nocapture`.
/// Set `CU_SHOW_LOGS` to select a recording and `CU_SHOW_CREATE_INDEX=1` to persist indexes.
#[cfg(feature = "resim")]
#[test]
#[ignore = "requires a complete show in logs/"]
fn profile_show_index() -> CuResult<()> {
    use std::time::Instant;

    with_radio_stack(|| {
        let root = std::env::var_os("CU_SHOW_LOGS")
            .map(std::path::PathBuf::from)
            .unwrap_or_else(|| std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("logs"));
        let create = std::env::var("CU_SHOW_CREATE_INDEX").as_deref() == Ok("1");
        let start = Instant::now();
        let builder = resim::plan(&root)?.create_index(create);
        let discovered = Instant::now();
        let mut session = builder.open_debug(Coverage::Strict)?;
        let opened = Instant::now();
        eprintln!(
            "Discovery {:?}, indexing {:?}, open {:?}",
            discovered - start,
            opened - discovered,
            opened - start
        );
        session.goto_cl(&Participant::new("drone", 42), 3)?;
        assert_eq!(session.frontier().unwrap().participants.len(), COUNT + 1);
        Ok(())
    })
}
