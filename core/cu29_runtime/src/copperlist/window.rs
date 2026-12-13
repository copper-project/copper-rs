//! Scoped serial access to the prepared lists following an admitted producer.

use super::{CopperList, CuListZeroedInit};
use cu29_traits::CopperListTuple;

/// Borrow the admitted list and the two slices after it in circular order.
pub(crate) fn split_current<T>(slots: &mut [T], index: usize) -> (&mut T, &mut [T], &mut [T]) {
    let (head, tail) = slots.split_at_mut(index);
    let (current, tail) = tail.split_first_mut().expect("admitted physical slot");
    (current, tail, head)
}

fn following_slot<'a, T>(tail: &'a mut [T], head: &'a mut [T], offset: usize) -> Option<&'a mut T> {
    let index = offset.checked_sub(1)?;
    if index < tail.len() {
        tail.get_mut(index)
    } else {
        head.get_mut(index - tail.len())
    }
}

/// Disjoint from the current list returned at serial admission. Generated code
/// borrows an individual field for one operation while it holds current inputs.
#[doc(hidden)]
pub struct FutureLists<'a, P: CopperListTuple>(pub(crate) FutureStorage<'a, P>);

pub(crate) enum FutureStorage<'a, P: CopperListTuple> {
    Ring(&'a mut [CopperList<P>], &'a mut [CopperList<P>]),
    #[cfg(feature = "telemetry")]
    Manual(
        &'a mut [alloc::boxed::Box<CopperList<P>>],
        &'a mut [alloc::boxed::Box<CopperList<P>>],
    ),
    #[cfg(feature = "async-cl-io")]
    Arena {
        source: u64,
        slots: &'a mut crate::arena::DispatchSlots<P>,
    },
}

impl<P: CuListZeroedInit> FutureLists<'_, P> {
    pub fn with_field<F, R>(
        &mut self,
        offset: usize,
        field: fn(&mut P) -> &mut F,
        use_field: impl FnOnce(&mut F) -> R,
    ) -> Option<R> {
        if offset == 0 || offset > P::LOOKAHEAD {
            return None;
        }
        let list = match &mut self.0 {
            FutureStorage::Ring(tail, head) => following_slot(tail, head, offset)?,
            #[cfg(feature = "telemetry")]
            FutureStorage::Manual(tail, head) => following_slot(tail, head, offset)?.as_mut(),
            #[cfg(feature = "async-cl-io")]
            FutureStorage::Arena { source, slots } => {
                let token = slots.reservation(*source + offset as u64)?;
                return slots.with_reserved_field(token, field, use_field);
            }
        };
        Some(use_field(field(&mut list.msgs)))
    }
}
