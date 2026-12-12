//! Dispatcher ownership of free and reserved arena slots.

use super::{CuSlotLease, allocate_slots};
use crate::copperlist::{CuListZeroedInit, Reservation, Reservations};
use cu29_traits::{CopperListTuple, CuResult};

/// Dispatcher-owned arena leases, indexed by absolute ID modulo storage capacity.
/// Absent leases are executing or retained by output. Lane admission has its own
/// (usually smaller) ring indexed modulo the concurrency limit.
#[doc(hidden)]
pub struct DispatchSlots<P: CopperListTuple> {
    slots: Vec<Option<CuSlotLease<P>>>,
    reserved: Reservations,
}

impl<P: CopperListTuple> DispatchSlots<P> {
    pub(crate) fn new(count: usize, first: u64) -> Self
    where
        P: CuListZeroedInit,
    {
        Self {
            slots: (0..count).map(|_| None).collect(),
            reserved: Reservations::new::<P>(first),
        }
    }

    #[inline]
    pub fn recycle(&mut self, lease: CuSlotLease<P>) {
        let index = lease.index();
        debug_assert!(self.slots[index].is_none());
        self.slots[index] = Some(lease);
    }

    /// Repeated attempts only initialize the missing suffix. The dispatcher
    /// may commit other work or reclaim output before trying again.
    pub fn try_reserve(&mut self) -> CuResult<bool>
    where
        P: CuListZeroedInit,
    {
        let count = self.slots.len();
        if P::LOOKAHEAD >= count {
            return Err("CopperList arena is too small for its reservation window".into());
        }
        self.reserved.prepare(P::LOOKAHEAD, |id| {
            let Some(lease) = &mut self.slots[(id % count as u64) as usize] else {
                return false;
            };
            lease.reset(id);
            true
        })
    }

    /// Take the next lease only after the entire producer window is ready.
    pub fn try_admit(&mut self) -> CuResult<Option<CuSlotLease<P>>>
    where
        P: CuListZeroedInit,
    {
        let id = self.reserved.next();
        let index = (id % self.slots.len() as u64) as usize;
        if P::LOOKAHEAD == 0 && self.reserved.len() == 0 {
            let Some(mut lease) = self.slots[index].take() else {
                return Ok(None);
            };
            lease.reset(self.reserved.admit_direct());
            return Ok(Some(lease));
        }
        if !self.try_reserve()? {
            return Ok(None);
        }
        self.reserved.admit();
        Ok(self.slots[index].take())
    }

    pub fn reservation(&self, id: u64) -> Option<Reservation> {
        self.reserved.token(id)
    }

    /// Exclusive projection for single-step execution, while lanes are stopped.
    pub(crate) fn with_reserved_field<F, R>(
        &mut self,
        token: Reservation,
        field: fn(&mut P) -> &mut F,
        use_field: impl FnOnce(&mut F) -> R,
    ) -> Option<R> {
        let index = self.reserved.slot(token, self.slots.len())?;
        Some(use_field(field(&mut self.slots[index].as_mut()?.msgs)))
    }

    pub(crate) fn restart(&mut self, id: u64) {
        self.reserved.restart(id);
    }

    pub(crate) fn available(&self) -> usize {
        self.slots.iter().filter(|slot| slot.is_some()).count() - self.reserved.len()
    }

    pub(crate) fn drain(&mut self) -> impl Iterator<Item = CuSlotLease<P>> + '_ {
        self.slots.iter_mut().filter_map(Option::take)
    }
}

/// Idle leases returned by output, plus the reservation window shared between
/// explicit stepping and the continuous dispatcher.
pub(crate) struct ArenaPool<P: CopperListTuple> {
    pub(crate) free: Vec<CuSlotLease<P>>,
    pub(crate) dispatch: Option<DispatchSlots<P>>,
}

impl<P: CopperListTuple> ArenaPool<P> {
    pub(crate) fn new(count: usize) -> Self
    where
        P: CuListZeroedInit,
    {
        Self {
            free: if count == 0 {
                Vec::new()
            } else {
                allocate_slots(count)
            },
            dispatch: (count != 0 && P::LOOKAHEAD > 0).then(|| DispatchSlots::new(count, 0)),
        }
    }

    pub(crate) fn take_dispatch(&mut self, count: usize, next: u64) -> DispatchSlots<P>
    where
        P: CuListZeroedInit,
    {
        let mut slots = self
            .dispatch
            .take()
            .unwrap_or_else(|| DispatchSlots::new(count, next));
        if P::LOOKAHEAD == 0 {
            slots.restart(next);
        }
        for lease in self.free.drain(..) {
            slots.recycle(lease);
        }
        slots
    }

    pub(crate) fn finish_dispatch(&mut self, mut slots: DispatchSlots<P>)
    where
        P: CuListZeroedInit,
    {
        // A managed loop can yield to single stepping without stopping the mission.
        if P::LOOKAHEAD == 0 {
            self.free.extend(slots.drain());
        }
        self.dispatch = Some(slots);
    }

    pub(crate) fn try_admit(&mut self, id: u64) -> CuResult<Option<CuSlotLease<P>>>
    where
        P: CuListZeroedInit,
    {
        if P::LOOKAHEAD == 0 {
            return Ok(self.free.pop().map(|mut slot| {
                slot.reset(id);
                slot
            }));
        }
        let slots = self.dispatch.as_mut().expect("arena reservation storage");
        debug_assert_eq!(slots.reserved.next(), id);
        for lease in self.free.drain(..) {
            slots.recycle(lease);
        }
        slots.try_admit()
    }

    pub(crate) fn available(&self) -> usize {
        self.free.len() + self.dispatch.as_ref().map_or(0, DispatchSlots::available)
    }

    pub(crate) fn prepare_keyframes(&mut self, capacities: &[usize]) {
        if capacities.is_empty() {
            return;
        }
        let slot = self
            .free
            .first_mut()
            .or_else(|| self.dispatch.as_mut()?.slots.iter_mut().flatten().next());
        if let Some(slot) = slot {
            slot.prepare_keyframes(capacities);
        }
    }
}
