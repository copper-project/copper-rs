//! Single-threaded browser transport. The show assigns a distinct payload type
//! to each route. Keep Copper envelopes intact for the simulated delay queues.
use crate::{
    COUNT,
    epoch::Report,
    link::{Membership, Rx, RxId, Tx, TxId},
};
use cu29::prelude::*;
use std::{
    any::{Any, TypeId},
    cell::RefCell,
    collections::{HashMap, VecDeque},
    rc::Rc,
};

type Inbox = HashMap<TypeId, VecDeque<Rc<dyn Any>>>;
struct Bus {
    members: Membership,
    inboxes: Vec<Inbox>,
}
thread_local! {
    static BUS: RefCell<Bus> = RefCell::new({
        let mut members = Membership::default();
        for id in 0..COUNT {
            members.set(id as u32, true);
        }
        // Drone IDs index the first COUNT mailboxes. Ground observes reports only.
        Bus {
            members,
            inboxes: (0..=COUNT).map(|_| Inbox::new()).collect(),
        }
    });
}

pub fn depart(id: usize) {
    BUS.with_borrow_mut(|bus| {
        bus.members.set(id as u32, false);
        bus.inboxes[id].clear();
    });
}

fn deliver<T: CuMsgPayload, const B: usize>(
    ctx: &CuContext,
    mut sample: CuMsg<T>,
    to: &CuRecipients<B>,
) {
    sample.metadata.set_origin(CuMsgOrigin {
        subsystem_code: ctx.subsystem_code(),
        instance_id: ctx.instance_id(),
        cl_id: ctx.cl_id(),
    });
    let sample = Rc::new(sample);
    BUS.with_borrow_mut(|bus| {
        let mut push = |id: usize| {
            bus.inboxes[id]
                .entry(TypeId::of::<T>())
                .or_default()
                .push_back(sample.clone())
        };
        if TypeId::of::<T>() == TypeId::of::<Report>() {
            push(COUNT);
        } else {
            match to {
                CuRecipients::All => bus.members.members().for_each(|id| push(id as usize)),
                CuRecipients::One(id) => {
                    if bus.members.contains(*id) {
                        push(*id as usize)
                    }
                }
                CuRecipients::Many(set) => set
                    .members()
                    .filter(|&id| bus.members.contains(id))
                    .for_each(|id| push(id as usize)),
            }
        }
    });
}

#[derive(Reflect)]
pub struct Bridge;
impl Freezable for Bridge {}
impl CuBridge for Bridge {
    type Tx = Tx;
    type Rx = Rx;
    type Resources<'r> = ();
    fn new(
        _: Option<&ComponentConfig>,
        _: &[BridgeChannelConfig<TxId>],
        _: &[BridgeChannelConfig<RxId>],
        _: (),
    ) -> CuResult<Self> {
        Ok(Self)
    }
    fn send<'a, T: CuMsgPayload + 'a>(
        &mut self,
        ctx: &CuContext,
        _: &'static BridgeChannel<TxId, T>,
        msg: &CuMsg<T>,
    ) -> CuResult<()> {
        if msg.payload().is_some() {
            deliver(ctx, msg.clone(), &CuRecipients::<32>::All);
        }
        Ok(())
    }
    fn receive<'a, T: CuMsgPayload + 'a>(
        &mut self,
        ctx: &CuContext,
        _: &'static BridgeChannel<RxId, T>,
        msg: &mut CuMsg<T>,
    ) -> CuResult<()> {
        BUS.with_borrow_mut(|bus| {
            *msg = CuMsg::default();
            if let Some(view) = (msg as &mut dyn Any).downcast_mut::<CuMsg<Membership>>() {
                view.set_payload(bus.members);
                view.tov = Tov::Time(ctx.now());
            } else if let Some(sample) = bus.inboxes[ctx.instance_id() as usize]
                .get_mut(&TypeId::of::<T>())
                .and_then(VecDeque::pop_front)
            {
                msg.clone_from(sample.downcast_ref().unwrap());
            }
        });
        Ok(())
    }
}
impl Bridge {
    pub fn configure_addressed_tx<T>(
        &mut self,
        _: &'static BridgeChannel<TxId, T>,
        inventory: &'static [(u16, u32)],
    ) -> CuResult<()> {
        if inventory != [(crate::sim::drone_code(), COUNT as u32)] {
            return Err("Expected the drone subsystem as the sole addressed destination".into());
        }
        Ok(())
    }
    pub fn configure_addressed_rx<T>(
        &mut self,
        _: &'static BridgeChannel<RxId, T>,
        count: u32,
    ) -> CuResult<()> {
        if count != COUNT as u32 {
            return Err("Addressed receiver count does not match the fleet".into());
        }
        Ok(())
    }
    pub fn send_addressed<T: CuMsgPayload, const N: usize, const B: usize>(
        &self,
        ctx: &CuContext,
        _: &'static BridgeChannel<TxId, T>,
        msg: &CuMsg<CuTxBatch<T, N, B>>,
    ) -> CuResult<()> {
        for item in msg.payload().into_iter().flat_map(|batch| &batch.0) {
            if item
                .subsystem
                .is_some_and(|code| code != crate::sim::drone_code())
            {
                return Err("Unknown addressed subsystem".into());
            }
            let mut sample = CuMsg::new(Some(item.payload.clone()));
            sample.tov = msg.tov;
            deliver(ctx, sample, &item.to);
        }
        Ok(())
    }
    pub fn receive_batched<T: CuMsgPayload, const N: usize>(
        &self,
        ctx: &CuContext,
        _: &'static BridgeChannel<RxId, T>,
        msg: &mut CuMsg<CuRxBatch<T, N>>,
    ) -> CuResult<()> {
        BUS.with_borrow_mut(|bus| {
            let id = if TypeId::of::<T>() == TypeId::of::<Report>() {
                COUNT
            } else {
                ctx.instance_id() as usize
            };
            msg.clear_payload();
            if let Some(queue) = bus.inboxes[id].get_mut(&TypeId::of::<T>()) {
                for sample in queue.drain(..N.min(queue.len())) {
                    msg.payload_mut()
                        .get_or_insert_default()
                        .0
                        .push(sample.downcast_ref::<CuMsg<T>>().unwrap().clone());
                }
            }
        });
        Ok(())
    }
}
