//! Typed Multi-Copper bus adapters. Resolve the deployment inventory once at startup.
use super::*;
use zenoh::Wait;

#[derive(Clone, Copy, Debug)]
pub(super) enum Addressing {
    Broadcast,
    Send(&'static [(u16, u32)]),
    Receive(u32),
}

fn group_route(prefix: &str, subsystem: u16) -> CuResult<KeyExpr<'static>> {
    KeyExpr::new(format!("{prefix}/{subsystem}"))
        .map_err(cu_error_map("ZenohBridge: Invalid destination subsystem"))
}

fn instance_key(group: &KeyExpr<'_>, instance: u32) -> CuResult<KeyExpr<'static>> {
    KeyExpr::new(format!("{group}/{instance}"))
        .map_err(cu_error_map("ZenohBridge: Invalid destination"))
}

impl Addressing {
    pub(super) fn rx_routes(
        &self,
        prefix: &str,
        ctx: &CuContext,
    ) -> CuResult<(KeyExpr<'static>, Option<KeyExpr<'static>>)> {
        match self {
            Self::Broadcast => {
                let key = KeyExpr::new(instance_route(prefix, ctx.instance_id()))
                    .map_err(cu_error_map("ZenohBridge: Invalid Rx key expression"))?;
                Ok((key, None))
            }
            Self::Receive(count) if ctx.instance_id() < *count => {
                let group = group_route(prefix, ctx.subsystem_code())?;
                Ok((instance_key(&group, ctx.instance_id())?, Some(group)))
            }
            _ => {
                Err("ZenohBridge: invalid addressed receiver or instance outside inventory".into())
            }
        }
    }
}

pub(super) enum Publisher {
    Broadcast(zenoh::pubsub::Publisher<'static>),
    Addressed {
        session: zenoh::Session,
        targets: Vec<Target>,
    },
}

pub(super) struct Target {
    subsystem: u16,
    group: KeyExpr<'static>,
    keys: Vec<KeyExpr<'static>>,
}

impl Publisher {
    pub(super) fn start<Id: Copy>(
        session: &zenoh::Session,
        channel: &ZenohChannelConfig<Id>,
        instance: u32,
    ) -> CuResult<Self> {
        match channel.addressing {
            Addressing::Broadcast => {
                let key = KeyExpr::<'static>::new(instance_route(&channel.route, instance))
                    .map_err(cu_error_map("ZenohBridge: Invalid Tx key expression"))?;
                Ok(Self::Broadcast(
                    session
                        .declare_publisher(key)
                        .wait()
                        .map_err(cu_error_map("ZenohBridge: Failed to declare publisher"))?,
                ))
            }
            Addressing::Send(inventory) => {
                let mut targets = Vec::with_capacity(inventory.len());
                for &(subsystem, count) in inventory {
                    let group = group_route(&channel.route, subsystem)?;
                    let keys = (0..count)
                        .map(|id| instance_key(&group, id))
                        .collect::<CuResult<_>>()?;
                    targets.push(Target {
                        subsystem,
                        group,
                        keys,
                    });
                }
                Ok(Self::Addressed {
                    session: session.clone(),
                    targets,
                })
            }
            Addressing::Receive(_) => Err("ZenohBridge: receiver used for transmission".into()),
        }
    }
}

fn configure<Id: Copy + Eq>(
    channels: &mut [ZenohChannelConfig<Id>],
    id: Id,
    addressing: Addressing,
) -> CuResult<()> {
    let channel = channels
        .iter_mut()
        .find(|ch| ch.id == id)
        .ok_or_else(|| CuError::from("ZenohBridge: unknown addressed channel"))?;
    if channel.route.is_empty()
        || channel.route.contains('*')
        || channel.route.contains("{instance_id}")
    {
        return Err("ZenohBridge: addressed channels require a concrete group prefix".into());
    }
    #[cfg(feature = "membership")]
    if matches!(channel.queue, RxQueueConfig::Membership(_)) {
        return Err("ZenohBridge: membership cannot be addressed".into());
    }
    channel.addressing = addressing;
    Ok(())
}

impl<Tx, Rx, const LIMIT: usize, const BYTES: usize> ZenohBridge<Tx, Rx, LIMIT, BYTES>
where
    Tx: BridgeChannelSet + 'static,
    Rx: BridgeChannelSet + 'static,
    Tx::Id: core::fmt::Debug + Send + Sync + 'static,
    Rx::Id: core::fmt::Debug + Send + Sync + 'static,
{
    #[doc(hidden)]
    pub fn configure_addressed_tx<T>(
        &mut self,
        channel: &'static BridgeChannel<Tx::Id, T>,
        inventory: &'static [(u16, u32)],
    ) -> CuResult<()> {
        configure(
            &mut self.tx_channels,
            channel.id,
            Addressing::Send(inventory),
        )
    }

    #[doc(hidden)]
    pub fn configure_addressed_rx<T>(
        &mut self,
        channel: &'static BridgeChannel<Rx::Id, T>,
        count: u32,
    ) -> CuResult<()> {
        configure(
            &mut self.rx_channels,
            channel.id,
            Addressing::Receive(count),
        )
    }

    /// Publish each value to its selected instances. Only the inner value is encoded.
    pub fn send_addressed<T: CuMsgPayload, const N: usize, const B: usize>(
        &self,
        ctx: &CuContext,
        channel: &'static BridgeChannel<Tx::Id, T>,
        msg: &CuMsg<CuTxBatch<T, N, B>>,
    ) -> CuResult<()> {
        let Some(batch) = msg.payload().filter(|b| !b.is_empty()) else {
            return Ok(());
        };
        let tx = self
            .ctx
            .as_ref()
            .and_then(|runtime| runtime.tx_channels.iter().find(|ch| ch.id == channel.id))
            .ok_or_else(|| CuError::from("ZenohBridge: addressed sender not started"))?;
        let Publisher::Addressed { session, targets } = &tx.publisher else {
            return Err("ZenohBridge: channel is not addressed".into());
        };
        let target_for = |subsystem| match (subsystem, targets.as_slice()) {
            (None, [only]) => Ok(only),
            (None, _) => Err(CuError::from(
                "ZenohBridge: specify a destination subsystem",
            )),
            (Some(code), _) => targets
                .iter()
                .find(|target| target.subsystem == code)
                .ok_or_else(|| CuError::from("ZenohBridge: unknown destination subsystem")),
        };
        // Reject an invalid batch before publishing even its first entry.
        for item in &batch.0 {
            let target = target_for(item.subsystem)?;
            if !matches!(item.to, CuRecipients::All)
                && item
                    .to
                    .members(target.keys.len() as u32)
                    .any(|id| id as usize >= target.keys.len())
            {
                return Err("ZenohBridge: destination outside instance inventory".into());
            }
        }
        let attachment = ZBytes::from(encode_attachment(ctx, msg)?);
        for item in &batch.0 {
            let target = target_for(item.subsystem)?;
            if let CuRecipients::Many(set) = &item.to
                && set.members().next().is_none()
            {
                continue;
            }
            let encoded = ZBytes::from(encode_payload(tx.wire_format, &item.payload)?);
            let publish = |key: &KeyExpr<'static>| {
                session
                    .put(key, encoded.clone())
                    .encoding(tx.wire_format.encoding())
                    .attachment(attachment.clone())
                    .congestion_control(zenoh::qos::CongestionControl::Drop)
                    .wait()
                    .map_err(cu_error_map("ZenohBridge: addressed publication failed"))
            };
            match &item.to {
                CuRecipients::All => publish(&target.group)?,
                CuRecipients::One(id) => publish(&target.keys[*id as usize])?,
                CuRecipients::Many(set) => {
                    for id in set.members() {
                        publish(&target.keys[id as usize])?;
                    }
                }
            }
        }
        Ok(())
    }

    /// Drain at most N samples into the graph slot, retaining individual origins and ToVs.
    pub fn receive_batched<T: CuMsgPayload, const N: usize>(
        &self,
        ctx: &CuContext,
        channel: &'static BridgeChannel<Rx::Id, T>,
        msg: &mut CuMsg<CuRxBatch<T, N>>,
    ) -> CuResult<()> {
        const {
            assert!(N > 0, "Receive batch capacity must be nonzero");
        }
        let rx = self.receiver(ctx, channel.id)?;
        msg.metadata.clear_origin();
        msg.tov = Tov::None;
        let batch = msg.payload_mut().get_or_insert_default();
        batch.0.clear();
        while !batch.0.is_full() {
            let mut slot = CuMsg::default();
            if !Self::read_one(rx, ctx, &mut slot)? {
                break;
            }
            batch.0.push(slot);
        }
        if batch.is_empty() {
            msg.clear_payload();
        }
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    tx_channels! { data => u32 = "addressed/test" }
    rx_channels! { data => u32 = "addressed/test" }

    #[test]
    fn invalid_destinations_do_not_publish_a_partial_batch() {
        let ctx = CuContext::builder(RobotClock::new()).build();
        let cfg = zenoh::Config::from_json5(
            r#"{scouting:{multicast:{enabled:false}},listen:{endpoints:["tcp/127.0.0.1:0"]}}"#,
        )
        .unwrap();
        let session = zenoh::open(cfg).wait().unwrap();
        let mut bridge = ZenohBridge::<TxChannels, RxChannels>::new(
            None,
            &[BridgeChannelConfig::from_static(
                &TxChannels::DATA,
                None,
                None,
            )],
            &[BridgeChannelConfig::from_static(
                &RxChannels::DATA,
                None,
                None,
            )],
            (),
        )
        .unwrap();
        bridge.set_shared_sessions(&session, &session).unwrap();
        bridge
            .configure_addressed_tx(&TxChannels::DATA, &[(0, 3), (1, 2)])
            .unwrap();
        bridge.configure_addressed_rx(&RxChannels::DATA, 3).unwrap();
        bridge.rx_channels[0].queue = RxQueueConfig::Fifo;
        bridge.start(&ctx).unwrap();
        let mut msg = CuMsg::new(Some(CuTxBatch::<u32, 2>::default()));
        let batch = msg.payload_mut().as_mut().unwrap();
        batch.send_to_subsystem(0, 0, 1).unwrap();
        batch.send_to(1, 2).unwrap();
        for (subsystem, id) in [(None, 1), (Some(3), 0), (Some(1), 2)] {
            let item = &mut msg.payload_mut().as_mut().unwrap().0[1];
            item.subsystem = subsystem;
            item.to = CuRecipients::One(id);
            assert!(
                bridge
                    .send_addressed(&ctx, &TxChannels::DATA, &msg)
                    .is_err()
            );
        }
        let mut rx = CuMsg::default();
        bridge.receive(&ctx, &RxChannels::DATA, &mut rx).unwrap();
        assert!(rx.payload().is_none());
        msg.payload_mut().as_mut().unwrap().0.pop();
        bridge
            .send_addressed(&ctx, &TxChannels::DATA, &msg)
            .unwrap();
        bridge.receive(&ctx, &RxChannels::DATA, &mut rx).unwrap();
        assert_eq!(rx.payload(), Some(&1));

        // Even with several instances, All emits exactly one sample per chosen subsystem.
        let wire = session
            .declare_subscriber("addressed/test/**")
            .wait()
            .unwrap();
        let batch = msg.payload_mut().as_mut().unwrap();
        batch.0.clear();
        batch.send_to_subsystem(1, CuRecipients::All, 11).unwrap();
        batch.send_to_subsystem(0, CuRecipients::All, 22).unwrap();
        bridge
            .send_addressed(&ctx, &TxChannels::DATA, &msg)
            .unwrap();
        for group in ["addressed/test/1", "addressed/test/0"] {
            assert_eq!(wire.try_recv().unwrap().unwrap().key_expr().as_str(), group);
        }
        assert!(wire.try_recv().unwrap().is_none());
        bridge.receive(&ctx, &RxChannels::DATA, &mut rx).unwrap();
        assert_eq!(rx.payload(), Some(&22));
        bridge.receive(&ctx, &RxChannels::DATA, &mut rx).unwrap();
        assert!(rx.payload().is_none());
        bridge.stop(&ctx).unwrap();
    }
}
