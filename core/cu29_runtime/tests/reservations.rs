//! Nonzero lookahead fixtures exercise the storage contract before connection
//! delivery offsets are exposed in configuration.
use bincode::{Decode, Encode};
use cu29_runtime::copperlist::{CopperListState, CuListZeroedInit};
use cu29_runtime::curuntime::SyncCopperListsManager;
use cu29_traits::{CuResult, ErasedCuStampedData, ErasedCuStampedDataSet, MatchingTasks};
use serde::{Deserialize, Serialize};

#[derive(Debug, Default, Encode, Decode, Serialize, Deserialize)]
struct Messages<const DISTRIBUTED: bool, const H: usize> {
    future: Option<u64>,
}

impl<const D: bool, const H: usize> MatchingTasks for Messages<D, H> {
    fn get_all_task_ids() -> &'static [&'static str] {
        &[]
    }
}

impl<const D: bool, const H: usize> ErasedCuStampedDataSet for Messages<D, H> {
    fn cumsgs(&self) -> Vec<&dyn ErasedCuStampedData> {
        Vec::new()
    }
}

impl<const D: bool, const H: usize> CuListZeroedInit for Messages<D, H> {
    const DISTRIBUTED: bool = D;
    const LOOKAHEAD: usize = H;

    fn init_zeroed(&mut self) {
        self.future = None;
    }
}

fn run_serial(manager: &mut SyncCopperListsManager<Messages<false, 1>, 2>) -> CuResult<()> {
    for id in 0u64..12 {
        let (current, mut future) = manager.create_with_window()?;
        assert_eq!((current.id, current.msgs.future), (id, id.checked_sub(1)));
        current.change_state(CopperListState::Processing);
        future
            .with_field(1, |m| &mut m.future, |f| *f = Some(current.id))
            .unwrap();
        let next = manager.reservation(id + 1).unwrap();
        assert_eq!(manager.reservation(id + 1), Some(next));
        assert_eq!(manager.next_cl_id(), id + 1);
        assert_eq!(
            manager.with_reserved_field(next, |m| &mut m.future, |f| *f),
            Some(Some(id))
        );
        manager.end_of_processing(id)?;
        manager.prepare_recorded_replay(id + 1)?;
        assert_eq!(manager.reservation(id + 1), Some(next));
    }
    let stale = manager.reservation(12).unwrap();
    manager.prepare_recorded_replay(11)?;
    let current = manager.create()?;
    assert_eq!((current.id, current.msgs.future), (11, None));
    let fresh = manager.reservation(12).unwrap();
    assert_ne!(stale, fresh);
    assert!(
        manager
            .with_reserved_field(stale, |m| &mut m.future, |_| ())
            .is_none()
    );
    manager.discard_current();
    manager.discard_reservations();
    assert!(manager.reservation(12).is_none());
    Ok(())
}

#[test]
fn serial_ring_wrap_and_seek() -> CuResult<()> {
    run_serial(&mut SyncCopperListsManager::new(None)?)
}

#[test]
fn replacement_dispatcher_rejects_handles_from_the_previous_mission() -> CuResult<()> {
    type Manager = SyncCopperListsManager<Messages<false, 1>, 2>;
    let token = {
        let mut previous = Manager::new(None)?;
        previous.create()?;
        previous.reservation(1).unwrap()
    };
    let mut replacement = Manager::new(None)?;
    replacement.create()?;
    assert!(replacement.reservation(1).is_some());
    assert!(
        replacement
            .with_reserved_field(token, |m| &mut m.future, |_| ())
            .is_none()
    );
    Ok(())
}

#[test]
fn farthest_field_survives_overlapping_windows() -> CuResult<()> {
    let mut manager = SyncCopperListsManager::<Messages<false, 3>, 4>::new(None)?;
    for id in 0u64..16 {
        let list = manager.create()?;
        assert_eq!(list.msgs.future, id.checked_sub(3));
        list.change_state(CopperListState::Processing);
        let target = manager.reservation(id + 3).unwrap();
        assert!(manager.reservation(id + 4).is_none());
        manager
            .with_reserved_field(target, |m| &mut m.future, |field| *field = Some(id))
            .unwrap();
        manager.end_of_processing(id)?;
    }
    Ok(())
}

#[cfg(feature = "telemetry")]
#[test]
fn manual_output_retains_only_admitted_captures() -> CuResult<()> {
    use cu29_runtime::manual_output::ManualRecord;
    let mut manager = SyncCopperListsManager::new(None)?;
    manager.enable_manual_output(2, 0)?;
    run_serial(&mut manager)?;
    let mut records = Vec::new();
    for _ in 0..3 {
        manager.service_manual_output(|record| {
            let ManualRecord::Capture(list) = record else {
                panic!("unexpected keyframe")
            };
            records.push((list.id, list.msgs.future));
            Ok(())
        })?;
    }
    assert_eq!(records, [(0, None), (1, Some(0))]);
    assert_eq!(manager.dropped_copperlists_total(), 10);
    Ok(())
}

#[test]
fn capacity_includes_execution_reservations_and_retained_output() {
    use cu29_runtime::planner::validate_copperlist_capacity;
    assert!(validate_copperlist_capacity(3, 2, 1, 6).is_ok());
    assert!(validate_copperlist_capacity(3, 2, 1, 5).is_err());
    assert!(validate_copperlist_capacity(usize::MAX, 1, 0, 2).is_err());
    assert!(SyncCopperListsManager::<Messages<false, 1>, 1>::new(None).is_err());
}

#[cfg(feature = "std")]
#[test]
fn single_steps_and_continuous_dispatch_share_the_prepared_generation() -> CuResult<()> {
    use cu29_runtime::curuntime::OwnedCopperListSubmission;
    let mut manager = SyncCopperListsManager::<Messages<true, 1>, 3>::new(None)?;
    for id in 0u64..10 {
        let mut current = manager.admit_iteration_slot()?;
        assert_eq!((current.id, current.msgs.future), (id, id.checked_sub(1)));
        let next = manager.reservation(id + 1).unwrap();
        manager
            .with_reserved_field(next, |m| &mut m.future, |f| *f = Some(id))
            .unwrap();
        current.start_processing();
        let OwnedCopperListSubmission::Recycled(slot) = manager.submit_slot(current)? else {
            panic!("sync output")
        };
        manager.recycle_slot(slot);
    }
    let token = manager.reservation(10).unwrap();
    let mut slots = manager.take_dispatch_slots();
    assert!(slots.try_reserve()?);
    assert!(slots.try_reserve()?);
    assert_eq!(slots.reservation(10), Some(token));
    let mut list = slots.try_admit()?.unwrap();
    assert_eq!((list.id, list.msgs.future), (10, Some(9)));
    assert!(slots.reservation(10).is_none());
    manager.note_admission(11);
    let future = slots.reservation(11).unwrap();
    // SAFETY: single producer, no readers, both leases held in this dispatcher.
    unsafe {
        cu29_runtime::arena::with_future_field::<_, _, _, 3>(
            list.as_ptr(),
            10,
            1,
            |m| core::ptr::addr_of_mut!((*m).future),
            |f| *f = Some(10),
        )
        .unwrap();
    }
    slots.recycle(list);
    manager.finish_dispatch(slots)?;
    assert_eq!(manager.next_cl_id(), 11);
    assert_eq!(manager.reservation(11), Some(future));
    let last = manager.admit_iteration_slot()?;
    assert_eq!((last.id, last.msgs.future), (11, Some(10)));
    manager.recycle_slot(last);
    manager.discard_reservations();
    assert!(manager.reservation(12).is_none());
    assert_eq!(manager.available_copper_lists()?, 3);
    Ok(())
}

#[cfg(feature = "parallel-rt")]
#[test]
fn lane_publication_survives_concurrent_promotion_across_arena_wrap() -> CuResult<()> {
    use cu29_runtime::{
        arena::with_future_field, copperlist::CopperList, parallel_rt::LaneExecutor,
    };
    let mut manager = SyncCopperListsManager::<Messages<true, 1>, 3>::new(None)?;
    manager.prepare_recorded_replay(2)?;
    let mut slots = manager.take_dispatch_slots();
    let lanes = LaneExecutor::new(2, 2, 1, 2);
    assert!(slots.try_reserve()?);
    let mut producer = slots.try_admit()?.unwrap();
    producer.start_processing();
    lanes.admit_with_keyframe(2, producer.as_ptr().cast(), core::ptr::null_mut(), 0);
    let (lent, borrowed) = std::sync::mpsc::sync_channel(0);
    std::thread::scope(|scope| -> CuResult<()> {
        let worker = scope.spawn(|| {
            lanes.register_worker(0);
            let source = lanes
                .wait_admitted(2)
                .unwrap()
                .cast::<CopperList<Messages<true, 1>>>();
            // SAFETY: this worker is the only writer. The consumer below waits
            // for publication. Both leases live until both lanes have joined.
            unsafe {
                with_future_field::<_, _, _, 3>(
                    source,
                    2,
                    1,
                    |m| core::ptr::addr_of_mut!((*m).future),
                    |field| {
                        *field = Some(42);
                        lent.send(()).unwrap();
                        lanes.wait_admitted(3).unwrap();
                        assert_eq!(*field, Some(42));
                    },
                )
                .unwrap()
            };
            lanes.publish_progress(0, 1, &[1], true);
        });
        borrowed.recv().unwrap();
        assert!(slots.try_reserve()?);
        let mut target = slots.try_admit()?.unwrap();
        target.start_processing();
        lanes.admit_with_keyframe(3, target.as_ptr().cast(), core::ptr::null_mut(), 0);
        let reader = scope.spawn(|| {
            lanes.register_worker(1);
            let ptr = lanes
                .wait_admitted(3)
                .unwrap()
                .cast::<CopperList<Messages<true, 1>>>();
            assert!(lanes.wait_progress(0, 1));
            // SAFETY: publication is visible and both leases are still held.
            assert_eq!(unsafe { (*ptr).msgs.future }, Some(42));
        });
        worker.join().unwrap();
        reader.join().unwrap();
        slots.recycle(target);
        Ok(())
    })?;
    slots.recycle(producer);
    manager.note_admission(4);
    manager.finish_dispatch(slots)?;
    manager.discard_reservations();
    assert_eq!(manager.available_copper_lists()?, 3);
    Ok(())
}

#[cfg(feature = "async-cl-io")]
mod async_output {
    use super::*;
    use cu29_runtime::copperlist::CopperList;
    use cu29_runtime::curuntime::{AsyncCopperListsManager, OwnedCopperListSubmission};
    use cu29_traits::WriteStream;
    use std::sync::Mutex;
    use std::sync::mpsc::{Receiver, SyncSender, sync_channel};
    use std::time::Duration;

    #[derive(Debug)]
    struct GatedOutput {
        started: SyncSender<u64>,
        release: Mutex<Receiver<()>>,
    }

    impl<const D: bool> WriteStream<CopperList<Messages<D, 1>>> for GatedOutput {
        fn log(&mut self, list: &CopperList<Messages<D, 1>>) -> CuResult<()> {
            self.started.send(list.id).unwrap();
            self.release
                .lock()
                .unwrap()
                .recv_timeout(Duration::from_secs(5))
                .unwrap();
            Ok(())
        }
    }

    #[test]
    fn slow_serial_output_keeps_the_future_value_when_a_capture_drops() -> CuResult<()> {
        let (started, writing) = sync_channel(1);
        let (release, resume) = sync_channel(1);
        let sink = GatedOutput {
            started,
            release: Mutex::new(resume),
        };
        let mut manager =
            AsyncCopperListsManager::<Messages<false, 1>, 3>::new(Some(Box::new(sink)))?;
        for id in 0u64..2 {
            let (list, mut future) = manager.create_with_window()?;
            assert_eq!(list.msgs.future, id.checked_sub(1));
            list.change_state(CopperListState::Processing);
            future
                .with_field(1, |m| &mut m.future, |f| *f = Some(list.id))
                .unwrap();
            manager.end_of_processing(id)?;
            if id == 0 {
                assert_eq!(writing.recv_timeout(Duration::from_secs(5)).unwrap(), 0);
            }
        }
        assert_eq!(manager.dropped_copperlists_total(), 1);
        release.send(()).unwrap();
        assert_eq!(manager.create()?.msgs.future, Some(1));
        manager.discard_current();
        manager.close_output()?;
        assert!(manager.reservation(3).is_none());
        assert!(writing.try_recv().is_err());
        Ok(())
    }

    #[test]
    fn dispatcher_reclaims_before_granting_another_window() -> CuResult<()> {
        let (started, writing) = sync_channel(1);
        let (release, resume) = sync_channel(1);
        let sink = GatedOutput {
            started,
            release: Mutex::new(resume),
        };
        let mut manager =
            AsyncCopperListsManager::<Messages<true, 1>, 3>::new(Some(Box::new(sink)))?;
        let mut slots = manager.take_dispatch_slots();
        assert!(slots.try_reserve()?);
        let mut oldest = slots.try_admit()?.unwrap();
        for id in 0u64..8 {
            assert!(slots.try_reserve()?);
            let next = slots.try_admit()?.unwrap();
            manager.note_admission(next.id + 1);
            oldest.start_processing();
            assert!(matches!(
                manager.submit_slot(oldest)?,
                OwnedCopperListSubmission::Pending
            ));
            assert_eq!(writing.recv_timeout(Duration::from_secs(5)).unwrap(), id);
            assert!(!slots.try_reserve()?);
            assert!(manager.try_reclaim_slot()?.is_none());
            release.send(()).unwrap();
            slots.recycle(manager.wait_reclaim_slot()?);
            oldest = next;
        }
        slots.recycle(oldest);
        manager.finish_dispatch(slots)?;
        manager.close_output()?;
        assert_eq!(manager.available_copper_lists()?, 3);
        assert!(writing.try_recv().is_err());
        Ok(())
    }
}
