//! Ownership handoff for manually serviced serial output.
use crate::copperlist::{
    CopperList, CuListZeroedInit, FutureLists, FutureStorage, Reservations, split_current,
};
use crate::curuntime::KeyFrame;
use alloc::{boxed::Box, collections::VecDeque, vec::Vec};
use cu29_traits::{CopperListTuple, CuResult};

/// Borrowed only while firmware services a completed record.
#[doc(hidden)]
pub enum ManualRecord<'a, P: CopperListTuple> {
    Capture(&'a CopperList<P>),
    KeyFrame(&'a KeyFrame),
}

pub(crate) struct ManualOutput<P: CopperListTuple> {
    slots: Vec<Box<CopperList<P>>>,
    reserved: Reservations,
    active: Option<usize>,
    free: Vec<Box<CopperList<P>>>,
    frames: Vec<KeyFrame>,
    frames_enabled: bool,
    pending: VecDeque<(Box<CopperList<P>>, Option<KeyFrame>)>,
    pub drops: u64,
    pub frame_drops: u64,
}

impl<P: CuListZeroedInit> ManualOutput<P> {
    pub fn new(count: u16, frame_count: u16) -> CuResult<Self> {
        if count == 0 {
            return Err("manual telemetry requires output slots".into());
        }
        let frames = (0..frame_count)
            .map(|_| KeyFrame::from_serialized(0, Default::default(), Vec::new()))
            .collect();
        let slot = || {
            let mut slot = Box::<CopperList<P>>::new_uninit();
            // SAFETY: the destination is aligned, uniquely owned, and uninitialized.
            unsafe {
                CopperList::init_in_place(slot.as_mut_ptr());
                slot.assume_init()
            }
        };
        Ok(Self {
            slots: (0..=P::LOOKAHEAD).map(|_| slot()).collect(),
            reserved: Reservations::new::<P>(0),
            active: None,
            free: (0..count).map(|_| slot()).collect(),
            pending: VecDeque::with_capacity(usize::from(count)),
            frames,
            frames_enabled: frame_count != 0,
            drops: 0,
            frame_drops: 0,
        })
    }
}

impl<P: CopperListTuple> ManualOutput<P> {
    pub fn next_cl_id(&self) -> u64 {
        self.reserved.next()
    }

    pub fn create(&mut self) -> CuResult<&mut CopperList<P>>
    where
        P: CuListZeroedInit,
    {
        if self.active.is_some() {
            return Err("manual capture already active".into());
        }
        let index = if P::LOOKAHEAD == 0 {
            self.slots[0].reset_for_runtime_use(self.reserved.admit_direct());
            0
        } else {
            let count = self.slots.len() as u64;
            self.reserved.prepare(P::LOOKAHEAD, |id| {
                self.slots[(id % count) as usize].reset_for_runtime_use(id);
                true
            })?;
            (self.reserved.admit() % count) as usize
        };
        self.active = Some(index);
        Ok(&mut self.slots[index])
    }

    pub fn create_with_window(&mut self) -> CuResult<(&mut CopperList<P>, FutureLists<'_, P>)>
    where
        P: CuListZeroedInit,
    {
        self.create()?;
        let (current, tail, head) =
            split_current(&mut self.slots, self.active.expect("admitted manual list"));
        Ok((current, FutureLists(FutureStorage::Manual(tail, head))))
    }

    pub fn current(&self) -> Option<&CopperList<P>> {
        Some(&self.slots[self.active?])
    }
    pub fn current_mut(&mut self) -> Option<&mut CopperList<P>> {
        Some(&mut self.slots[self.active?])
    }
    pub fn discard(&mut self) {
        self.active = None;
    }
    pub fn restart(&mut self, id: u64) {
        self.reserved.restart(id);
    }
    pub fn available(&self) -> usize {
        self.slots.len() - self.reserved.len() - usize::from(self.active.is_some())
    }

    pub fn reservation(&self, id: u64) -> Option<crate::copperlist::Reservation> {
        self.reserved.token(id)
    }

    pub fn with_reserved_field<F, R>(
        &mut self,
        token: crate::copperlist::Reservation,
        field: fn(&mut P) -> &mut F,
        use_field: impl FnOnce(&mut F) -> R,
    ) -> Option<R> {
        let index = self.reserved.slot(token, self.slots.len())?;
        Some(use_field(field(&mut self.slots[index].msgs)))
    }

    pub fn prepare_frames(&mut self, capacity: usize) -> CuResult<()> {
        for frame in self
            .frames
            .iter_mut()
            .chain(self.pending.iter_mut().filter_map(|(_, f)| f.as_mut()))
        {
            crate::curuntime::reserve_keyframe_capacity(frame, capacity)?;
        }
        Ok(())
    }
    pub fn complete(&mut self, frame: Option<&mut KeyFrame>) {
        let frame = frame.filter(|_| self.frames_enabled);
        let index = self.active.take().expect("completed manual capture");
        let Some(mut next) = self.free.pop() else {
            self.frame_drops = self.frame_drops.saturating_add(u64::from(frame.is_some()));
            self.drops = self.drops.saturating_add(1);
            return;
        };
        core::mem::swap(&mut self.slots[index], &mut next);
        let frame = frame.and_then(|current| {
            let Some(mut spare) = self.frames.pop() else {
                self.frame_drops = self.frame_drops.saturating_add(1);
                return None;
            };
            core::mem::swap(&mut spare, current);
            Some(spare)
        });
        self.pending.push_back((next, frame));
    }

    pub fn service(
        &mut self,
        send: impl FnOnce(ManualRecord<'_, P>) -> CuResult<()>,
    ) -> CuResult<()> {
        let Some((_, frame)) = self.pending.front_mut() else {
            return Ok(());
        };
        if let Some(frame) = frame.take() {
            let result = send(ManualRecord::KeyFrame(&frame));
            self.frames.push(frame);
            return result;
        }
        let (slot, _) = self.pending.pop_front().expect("pending capture");
        let result = send(ManualRecord::Capture(&slot));
        self.free.push(slot);
        result
    }
}
