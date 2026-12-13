//! The contiguous, initialized suffix immediately ahead of admission.
//! Only the dispatcher advances these cursors. The storage owner decides
//! when a recycled physical slot is available for another absolute ID.

use super::CuListZeroedInit;
use crate::sync_compat::{Mutex, lock};
use cu29_traits::{CuError, CuResult};

/// Identifies a prepared list within one dispatcher's current run.
#[doc(hidden)]
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub struct Reservation {
    id: u64,
    epoch: u64,
}

#[derive(Debug)]
pub(crate) struct Reservations {
    /// Oldest prepared ID awaiting admission.
    next: u64,
    /// Number of initialized, consecutive slots starting at `next`.
    count: usize,
    epoch: u64,
}

// Assigned only at startup, seek, or stop. A handle from a previous mission
// cannot name a replacement dispatcher that starts at the same CopperList ID.
fn fresh_epoch() -> u64 {
    static LAST: Mutex<u64> = Mutex::new(0);
    let mut last = lock(&LAST);
    *last = last
        .checked_add(1)
        .expect("CopperList reservation epoch exhausted");
    *last
}

impl Reservations {
    pub(crate) fn new<P: CuListZeroedInit>(first: u64) -> Self {
        Self {
            next: first,
            count: 0,
            epoch: if P::LOOKAHEAD == 0 { 0 } else { fresh_epoch() },
        }
    }

    pub(crate) fn next(&self) -> u64 {
        self.next
    }

    pub(crate) fn len(&self) -> usize {
        self.count
    }

    /// A blocked acquire leaves the prepared prefix intact for retry.
    pub(crate) fn prepare(
        &mut self,
        horizon: usize,
        mut initialize: impl FnMut(u64) -> bool,
    ) -> CuResult<bool> {
        self.next
            .checked_add(horizon as u64)
            .filter(|id| *id < u64::MAX)
            .ok_or_else(|| CuError::from("CopperList reservation ID exhausted"))?;
        while self.count <= horizon {
            if !initialize(self.next + self.count as u64) {
                return Ok(false);
            }
            self.count += 1;
        }
        Ok(true)
    }

    pub(crate) fn token(&self, id: u64) -> Option<Reservation> {
        (id.checked_sub(self.next)? < self.count as u64).then_some(Reservation {
            id,
            epoch: self.epoch,
        })
    }

    pub(crate) fn slot(&self, token: Reservation, capacity: usize) -> Option<usize> {
        (self.token(token.id) == Some(token)).then(|| (token.id % capacity as u64) as usize)
    }

    pub(crate) fn admit_direct(&mut self) -> u64 {
        let id = self.next;
        self.next = id.checked_add(1).expect("CopperList ID exhausted");
        id
    }

    pub(crate) fn admit(&mut self) -> u64 {
        assert!(self.count != 0, "admission needs a prepared CopperList");
        self.count -= 1;
        self.admit_direct()
    }

    pub(crate) fn restart(&mut self, id: u64) {
        self.next = id;
        self.count = 0;
        if self.epoch != 0 {
            self.epoch = fresh_epoch();
        }
    }
}
