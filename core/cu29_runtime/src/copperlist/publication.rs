//! Typed storage for one producer with consumers at different delivery offsets.

use alloc::sync::Arc;
use core::marker::PhantomData;
use core::ops::{Deref, DerefMut};

/// The physical slot can be reserved again while a later slot still records
/// the preceding publication. Its spare is private during that interval.
/// Every destination lies within one ring revolution and is reset before
/// this physical producer can publish a third generation.
#[doc(hidden)]
pub struct Publication<P> {
    active: Arc<P>,
    spare: Arc<P>,
}

impl<P: Default> From<P> for Publication<P> {
    fn from(value: P) -> Self {
        Self {
            active: Arc::new(value),
            spare: Arc::default(),
        }
    }
}

impl<P: Default> Default for Publication<P> {
    fn default() -> Self {
        Self::from(P::default())
    }
}

impl<P> Publication<P> {
    /// Constructs both cells directly in their final allocation.
    ///
    /// # Safety
    /// The initializer must write one complete, valid `P` into its supplied pointer.
    pub unsafe fn new_in_place(init: unsafe fn(*mut P)) -> Self {
        let cell = || {
            let mut cell = Arc::<P>::new_uninit();
            // SAFETY: this allocation is private and init initializes all of P.
            unsafe {
                init(Arc::get_mut(&mut cell).unwrap().as_mut_ptr());
                cell.assume_init()
            }
        };
        Self {
            active: cell(),
            spare: cell(),
        }
    }

    pub fn prepare(&mut self) {
        if Arc::strong_count(&self.active) != 1 {
            core::mem::swap(&mut self.active, &mut self.spare);
        }
    }

    pub fn deliver<M, Port: Project<P, M>>(&self, to: &mut Arrival<P, M, Port>) {
        to.publication = Some(Arc::clone(&self.active));
    }
}

impl<P> Deref for Publication<P> {
    type Target = P;
    fn deref(&self) -> &P {
        &self.active
    }
}
impl<P> DerefMut for Publication<P> {
    fn deref_mut(&mut self) -> &mut P {
        Arc::get_mut(&mut self.active).expect("published CopperList output is immutable")
    }
}

/// Generated projection of one statically typed port in the producer's output pack.
#[doc(hidden)]
pub trait Project<P, M> {
    fn get(pack: &P) -> &M;
}

/// One field shared by all readers of a port at the same positive offset.
/// The local value represents startup, or a message decoded for offline replay.
#[doc(hidden)]
pub struct Arrival<P, M, Port> {
    publication: Option<Arc<P>>,
    port: PhantomData<Port>,
    local: M,
}
impl<P, M, Port> From<M> for Arrival<P, M, Port> {
    fn from(local: M) -> Self {
        Self {
            publication: None,
            port: PhantomData,
            local,
        }
    }
}
impl<P, M: Default, Port> Default for Arrival<P, M, Port> {
    fn default() -> Self {
        Self::from(M::default())
    }
}
impl<P, M, Port> Arrival<P, M, Port> {
    fn release(&mut self) {
        self.publication = None;
    }
    pub fn restore(&mut self, recorded: &M)
    where
        M: Clone,
    {
        self.release();
        self.local.clone_from(recorded);
    }
}
impl<P, M, Port: Project<P, M>> Deref for Arrival<P, M, Port> {
    type Target = M;
    fn deref(&self) -> &M {
        match &self.publication {
            Some(pack) => Port::get(pack),
            None => &self.local,
        }
    }
}

impl<P, T: crate::cutask::CuMsgPayload, Port> Arrival<P, crate::cutask::CuMsg<T>, Port> {
    /// # Safety
    /// `dst` must be aligned and writable for one uninitialized arrival.
    pub unsafe fn init_in_place(dst: *mut Self) {
        // SAFETY: each field is initialized before exposing the arrival.
        unsafe {
            core::ptr::addr_of_mut!((*dst).publication).write(None);
            core::ptr::addr_of_mut!((*dst).port).write(PhantomData);
            crate::cutask::CuMsg::init_in_place(core::ptr::addr_of_mut!((*dst).local));
        }
    }

    pub fn reset(&mut self) {
        self.release();
        self.local.clear_payload();
        self.local.tov = Default::default();
        self.local.metadata = Default::default();
    }
}

// Offline streaming may restore metadata on an already shared message.
impl<P: Clone> Publication<P> {
    pub fn detach_for_replay(&mut self) -> &mut P {
        Arc::make_mut(&mut self.active)
    }
}
impl<P, M: Clone, Port: Project<P, M>> Arrival<P, M, Port> {
    pub fn detach_for_replay(&mut self) -> &mut M {
        if let Some(pack) = self.publication.take() {
            self.local.clone_from(Port::get(&pack));
        }
        &mut self.local
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    struct Value;
    impl Project<u64, u64> for Value {
        fn get(pack: &u64) -> &u64 {
            pack
        }
    }

    #[test]
    fn source_reuse_preserves_the_cell_held_by_later_lists() {
        let mut source = Publication::from(42_u64);
        let mut next = Arrival::<_, _, Value>::default();
        let mut last = Arrival::<_, _, Value>::default();
        source.deliver(&mut next);
        source.deliver(&mut last);
        source.prepare();
        *source = 43;

        assert!(core::ptr::eq(&*next, &*last));
        assert_eq!(*last, 42);
        source.deliver(&mut next);
        assert_eq!((*next, *last), (43, 42));
        assert!(core::ptr::eq(&*next, &*source));
    }
}
