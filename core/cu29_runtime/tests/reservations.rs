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
        let current = manager.create()?;
        assert_eq!((current.id, current.msgs.future), (id, id.checked_sub(1)));
        current.change_state(CopperListState::Processing);
        let next = manager.reservation(id + 1).unwrap();
        assert_eq!(manager.reservation(id + 1), Some(next));
        assert_eq!(manager.next_cl_id(), id + 1);
        manager
            .with_reserved_field(next, |m| &mut m.future, |field| *field = Some(id))
            .unwrap();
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
