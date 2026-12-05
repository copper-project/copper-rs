//! Operator channel declarations and the source task used by generated aliases.
//!
//! Enable `cu29/teleops` in both applications. Select `cu29/logstream` for a
//! host telemetry worker or `cu29/telemetry` for threadless telemetry service.
//! Generated channel sources emit the operator value. Use [`ObservedSource<T>`]
//! with the same inbox to also emit the CopperList ID the operator saw.
//! A custom [`Dispatch`] can inspect the schema's decoded update and robot tick
//! before publishing. A custom carrier can use the typed inboxes directly.
//!
//! Use an authenticated or trusted return carrier and matching channel schemas.
//! A successful submission only means that the local carrier accepted the packet.
use crate::prelude::*;
pub use cu29_logstream::teleops::*;

crate::resources!(for <T> where T: Send + Sync + 'static {
    inbox => Owned<Inbox<T>>,
});

/// Drains at most one admitted sample in each graph iteration.
#[derive(Reflect)]
#[reflect(no_field_bounds, from_reflect = false)]
pub struct Source<T: Send + Sync + 'static> {
    max_lag_cl: u64,
    #[reflect(ignore)]
    inbox: Inbox<T>,
}
impl<T: Send + Sync + 'static> Freezable for Source<T> {}
impl<T: CuMsgPayload + Send + Sync + 'static> CuSrcTask for Source<T> {
    type Output<'m> = CuMsg<T>;
    type Resources<'r> = Resources<T>;
    fn new(config: Option<&ComponentConfig>, resources: Resources<T>) -> CuResult<Self> {
        Ok(Self {
            max_lag_cl: config
                .map(|c| c.get::<u64>("max_lag_cl"))
                .transpose()?
                .flatten()
                .unwrap_or(1),
            inbox: resources.inbox.0,
        })
    }
    fn process<'o>(&mut self, ctx: &CuContext, out: &mut Self::Output<'o>) -> CuResult<()> {
        self.emit(ctx, out, |_, value| value);
        Ok(())
    }
}

impl<T: Send + Sync + 'static> Source<T> {
    fn emit<O: CuMsgPayload>(
        &self,
        ctx: &CuContext,
        out: &mut CuMsg<O>,
        payload: impl FnOnce(u64, T) -> O,
    ) {
        if let Some((id, tov, value)) = self.inbox.take(ctx.cl_id(), self.max_lag_cl) {
            self.inbox.record_emission(id, ctx.cl_id());
            out.set_payload(payload(id, value));
            out.tov = tov;
        } else {
            out.clear_payload();
            out.tov = Tov::None;
        }
    }
}

/// Operator input paired with the CopperList displayed when it was submitted.
#[derive(
    Default, Debug, Clone, Serialize, Deserialize, bincode::Encode, bincode::Decode, Reflect,
)]
#[reflect(from_reflect = false)]
pub struct Observed<T> {
    /// ID of the CopperList displayed at the operator station.
    pub observed_copperlist_id: u64,
    /// Value received on this operator channel.
    pub value: T,
}

/// A teleops source for graph tasks that acknowledge or order input by the
/// displayed CopperList. Wire the channel's inbox as for [`Source<T>`] and use
/// [`Observed<T>`] as the connection payload. The message carries the sample's ToV.
#[derive(Reflect)]
#[reflect(no_field_bounds, from_reflect = false)]
pub struct ObservedSource<T: Send + Sync + 'static>(#[reflect(ignore)] Source<T>);

impl<T: Send + Sync + 'static> Freezable for ObservedSource<T> {}
impl<T: CuMsgPayload + Send + Sync + 'static> CuSrcTask for ObservedSource<T>
where
    Observed<T>: CuMsgPayload,
{
    type Output<'m> = CuMsg<Observed<T>>;
    type Resources<'r> = Resources<T>;

    fn new(config: Option<&ComponentConfig>, resources: Resources<T>) -> CuResult<Self> {
        Source::new(config, resources).map(Self)
    }

    fn process<'o>(&mut self, ctx: &CuContext, out: &mut Self::Output<'o>) -> CuResult<()> {
        self.0
            .emit(ctx, out, |observed_copperlist_id, value| Observed {
                observed_copperlist_id,
                value,
            });
        Ok(())
    }
}
