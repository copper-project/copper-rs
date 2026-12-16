//! Typed Zenoh transport with bare payload bodies and Copper metadata attachments.

use cu29::cubridge::{
    BridgeChannel, BridgeChannelConfig, BridgeChannelInfo, BridgeChannelSet, CuBridge,
};
use cu29::prelude::*;
use serde::{Deserialize, Serialize};
use zenoh::bytes::Encoding;
use zenoh::bytes::ZBytes;
use zenoh::key_expr::KeyExpr;
use zenoh::{Config, Error as ZenohError};

mod addressed;
#[cfg(feature = "membership")]
mod membership;
use addressed::{Addressing, Publisher};

fn instance_route(route: &str, instance_id: u32) -> String {
    if route.contains("{instance_id}") {
        route.replace("{instance_id}", &instance_id.to_string())
    } else {
        route.to_owned()
    }
}

const DEFAULT_DECODE_LIMIT: usize = 16 * 1024 * 1024;

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum WireFormat {
    Bincode,
    Json,
    Cbor,
}

impl WireFormat {
    fn parse(value: &str) -> Option<Self> {
        match value.trim().to_ascii_lowercase().as_str() {
            "bincode" | "bin" | "binary" => Some(Self::Bincode),
            "json" => Some(Self::Json),
            "cbor" => Some(Self::Cbor),
            _ => None,
        }
    }

    fn encoding(self) -> Encoding {
        match self {
            Self::Bincode => Encoding::APPLICATION_OCTET_STREAM,
            Self::Json => Encoding::APPLICATION_JSON,
            Self::Cbor => Encoding::APPLICATION_CBOR,
        }
    }
}

/// Per-channel Rx queue strategy, configured via `queue_mode` in the channel config.
///
/// - `"ring"` (default): drops the OLDEST sample when full, so `receive` always yields the
///   newest one available. `ring_size` sets the depth (default 1, i.e. latest-wins).
/// - `"fifo"`: zenoh's default handler. Ordered, lossless, and bounded at
///   `API_DATA_RECEPTION_CHANNEL_SIZE` (256) — but a bridge consumes at most ONE sample per
///   `receive` call, so a channel whose publisher is faster than the consuming graph's rate
///   accumulates an unbounded backlog and the consumer reads ever-older samples. Ask for it
///   when every sample matters more than freshness and the publisher is known to be slower.
///
/// Measured on a loopback link, 724 B at 200 Hz against a consumer draining 100/s: with `fifo`
/// the consumer received sequence numbers 0..2490 contiguously while the publisher was at 5908 —
/// 12 s behind and growing linearly, with nothing dropped and no error on either side. The
/// publisher was NOT slowed (197 Hz sustained), so this is a staleness problem rather than a
/// back-pressure one, and it is invisible to a consumer that only checks whether samples arrive.
/// `ring` is the default because that failure is silent while a drop is not.
///
/// A leaking ring does NOT cost determinism. Resim copies every recorded task and bridge output
/// out of the CopperList and skips the implementation (`recorded_replay_step`), so no subscriber
/// runs at replay time and this setting has no effect there. A drop reaches the log as an empty
/// message with no origin, which removes a provenance edge rather than dangling one — see
/// `engine_replays_deterministically_when_a_ring_rx_leaks` in `cu29_runtime::distributed_replay`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum RxQueueConfig {
    Fifo,
    Ring {
        size: usize,
    },
    #[cfg(feature = "membership")]
    Membership(membership::Role),
}

impl RxQueueConfig {
    const DEFAULT: Self = Self::Ring { size: 1 };

    fn from_config(config: Option<&ComponentConfig>) -> CuResult<Self> {
        let Some(cfg) = config else {
            return Ok(Self::DEFAULT);
        };
        #[cfg(feature = "membership")]
        if let Some(role) = cfg.get_value::<membership::Role>("membership")? {
            if cfg
                .keys()
                .any(|key| matches!(key, "capacity" | "queue_mode" | "ring_size" | "wire_format"))
            {
                return Err("ZenohBridge: membership size is set by the bitmap type, data queue and wire settings do not apply".into());
            }
            return Ok(Self::Membership(role));
        }
        match cfg.get::<String>("queue_mode")?.as_deref() {
            Some("ring") | None => {
                // Zero would be rejected by `RingChannel::new` at declare time, which is a
                // confusing place for a config error to surface.
                let size = cfg.get::<u32>("ring_size")?.unwrap_or(1) as usize;
                if size == 0 {
                    return Err(CuError::from(
                        "ZenohBridge: ring_size must be at least 1".to_string(),
                    ));
                }
                Ok(Self::Ring { size })
            }
            Some("fifo") => Ok(Self::Fifo),
            Some(other) => Err(CuError::from(format!(
                "ZenohBridge: unknown queue_mode '{other}', expected fifo/ring"
            ))),
        }
    }
}

#[derive(Debug, Clone)]
struct ZenohChannelConfig<Id: Copy> {
    addressing: Addressing,
    id: Id,
    route: String,
    wire_format: WireFormat,
    /// Meaningful on Rx only; `new` rejects `queue_mode` on a Tx channel rather than ignoring it.
    queue: RxQueueConfig,
}

/// One receive queue per configured Rx channel.
enum ZenohSubscriber<const BYTES: usize> {
    #[cfg(feature = "membership")]
    Membership(Box<membership::Membership<BYTES>>),
    Fifo(zenoh::pubsub::Subscriber<zenoh::handlers::FifoChannelHandler<zenoh::sample::Sample>>),
    Ring(zenoh::pubsub::Subscriber<zenoh::handlers::RingChannelHandler<zenoh::sample::Sample>>),
}

// Addressed channels feed both subscriptions into the same Zenoh queue. This
// preserves arrival order and applies ring capacity once across all deliveries.
fn subscribe<H: zenoh::handlers::IntoHandler<zenoh::sample::Sample>>(
    rx: &zenoh::Session,
    key: KeyExpr<'static>,
    group: Option<KeyExpr<'static>>,
    queue: H,
    groups: &mut Vec<zenoh::pubsub::Subscriber<()>>,
) -> CuResult<zenoh::pubsub::Subscriber<H::Handler>>
where
    H::Handler: Send,
{
    let (callback, handler) = queue.into_handler();
    if let Some(group) = group {
        groups.push(
            zenoh::Wait::wait(rx.declare_subscriber(group).with(callback.clone())).map_err(
                cu_error_map("ZenohBridge: Failed to declare group subscriber"),
            )?,
        );
    }
    zenoh::Wait::wait(rx.declare_subscriber(key).with((callback, handler)))
        .map_err(cu_error_map("ZenohBridge: Failed to declare subscriber"))
}

struct ZenohTxChannel<Id: Copy> {
    id: Id,
    publisher: Publisher,
    wire_format: WireFormat,
}

struct ZenohRxChannel<Id: Copy, const BYTES: usize> {
    id: Id,
    subscriber: ZenohSubscriber<BYTES>,
    wire_format: WireFormat,
}

struct ZenohContext<TxId: Copy, RxId: Copy, const BYTES: usize> {
    session: Option<zenoh::Session>,
    local_subsystem_code: u16,
    local_instance_id: u32,
    tx_channels: Vec<ZenohTxChannel<TxId>>,
    rx_channels: Vec<ZenohRxChannel<RxId, BYTES>>,
    groups: Vec<zenoh::pubsub::Subscriber<()>>,
}

/// Copper metadata shipped out of band in the Zenoh attachment, next to a sample body that holds
/// only the payload. All peers must use the same layout. ToV is carried unchanged; publishers
/// and consumers must share a usable epoch and time scale, established outside this bridge.
/// Third-party publishers may supply this layout too; without it, receive time is the fallback.
#[derive(Debug, Clone, Copy, PartialEq, bincode::Encode, bincode::Decode)]
struct CopperBridgeAttachment {
    subsystem_code: u16,
    instance_id: u32,
    cl_id: u64,
    tov: Tov,
    /// Explicit rather than inferred from an empty body: a zero-sized payload encodes to 0 bytes
    /// under bincode.
    has_payload: bool,
}

/// Typed Zenoh bridge with a bincode receive budget of `DECODE_LIMIT` bytes
/// per payload or Copper metadata attachment. The default is 16 MiB.
/// With the `membership` feature, all presence channels carry
/// `CuMembership<MEMBERSHIP_BYTES>` (32 bytes for 256 IDs by default).
#[derive(Reflect)]
#[reflect(from_reflect = false, no_field_bounds, type_path = false)]
pub struct ZenohBridge<
    Tx,
    Rx,
    const DECODE_LIMIT: usize = DEFAULT_DECODE_LIMIT,
    const MEMBERSHIP_BYTES: usize = 32,
> where
    Tx: BridgeChannelSet + 'static,
    Rx: BridgeChannelSet + 'static,
    Tx::Id: Send + Sync + 'static,
    Rx::Id: Send + Sync + 'static,
{
    #[reflect(ignore)]
    session_config: Config,
    #[reflect(ignore)]
    shared_sessions: Option<(zenoh::Session, zenoh::Session)>,
    #[reflect(ignore)]
    tx_channels: Vec<ZenohChannelConfig<Tx::Id>>,
    #[reflect(ignore)]
    rx_channels: Vec<ZenohChannelConfig<Rx::Id>>,
    #[reflect(ignore)]
    ctx: Option<ZenohContext<Tx::Id, Rx::Id, MEMBERSHIP_BYTES>>,
}

impl<Tx, Rx, const DECODE_LIMIT: usize, const MEMBERSHIP_BYTES: usize> Freezable
    for ZenohBridge<Tx, Rx, DECODE_LIMIT, MEMBERSHIP_BYTES>
where
    Tx: BridgeChannelSet + 'static,
    Rx: BridgeChannelSet + 'static,
    Tx::Id: Send + Sync + 'static,
    Rx::Id: Send + Sync + 'static,
{
}

impl<Tx, Rx, const DECODE_LIMIT: usize, const MEMBERSHIP_BYTES: usize> cu29::reflect::TypePath
    for ZenohBridge<Tx, Rx, DECODE_LIMIT, MEMBERSHIP_BYTES>
where
    Tx: BridgeChannelSet + 'static,
    Rx: BridgeChannelSet + 'static,
    Tx::Id: Send + Sync + 'static,
    Rx::Id: Send + Sync + 'static,
{
    fn type_path() -> &'static str {
        "cu_zenoh_bridge::ZenohBridge"
    }

    fn short_type_path() -> &'static str {
        "ZenohBridge"
    }

    fn type_ident() -> Option<&'static str> {
        Some("ZenohBridge")
    }

    fn crate_name() -> Option<&'static str> {
        Some("cu_zenoh_bridge")
    }

    fn module_path() -> Option<&'static str> {
        Some("cu_zenoh_bridge")
    }
}

impl<Tx, Rx, const DECODE_LIMIT: usize, const MEMBERSHIP_BYTES: usize>
    ZenohBridge<Tx, Rx, DECODE_LIMIT, MEMBERSHIP_BYTES>
where
    Tx: BridgeChannelSet + 'static,
    Rx: BridgeChannelSet + 'static,
    Tx::Id: Send + Sync + 'static,
    Rx::Id: Send + Sync + 'static,
{
    /// Use caller-owned publisher and subscriber sessions on the next start.
    /// Pass the same session twice for local delivery. Stop leaves both sessions open.
    pub fn set_shared_sessions(
        &mut self,
        tx: &zenoh::Session,
        rx: &zenoh::Session,
    ) -> CuResult<()> {
        if self.ctx.is_some() {
            return Err(CuError::from(
                "ZenohBridge: set shared sessions before start",
            ));
        }
        self.shared_sessions = Some((tx.clone(), rx.clone()));
        Ok(())
    }

    /// Move unscheduled Rx channels into a separately driven bridge before startup.
    /// Shared sessions are retained so the host and graph use the same transport.
    pub fn split_rx(&mut self, ids: &[Rx::Id]) -> CuResult<Self> {
        if self.ctx.is_some()
            || ids
                .iter()
                .any(|id| !self.rx_channels.iter().any(|ch| ch.id == *id))
        {
            return Err("ZenohBridge: split configured Rx channels before startup".into());
        }
        let rx_channels = self
            .rx_channels
            .extract_if(.., |ch| ids.contains(&ch.id))
            .collect();
        Ok(Self {
            session_config: self.session_config.clone(),
            shared_sessions: self.shared_sessions.clone(),
            tx_channels: Vec::new(),
            rx_channels,
            ctx: None,
        })
    }

    fn parse_session_config(config: Option<&ComponentConfig>) -> CuResult<Config> {
        if let Some(config) = config {
            if let Some(path) = config.get::<String>("zenoh_config_file")? {
                return Config::from_file(&path).map_err(|e| {
                    CuError::from(format!("ZenohBridge: Failed to read config file: {e}"))
                });
            }
            if let Some(json) = config.get::<String>("zenoh_config_json")? {
                return Config::from_json5(&json).map_err(|e| {
                    CuError::from(format!("ZenohBridge: Failed to parse config json: {e}"))
                });
            }
        }
        Ok(Config::default())
    }

    fn parse_default_wire_format(config: Option<&ComponentConfig>) -> CuResult<WireFormat> {
        if let Some(config) = config
            && let Some(raw) = config.get::<String>("wire_format")?
        {
            return WireFormat::parse(&raw).ok_or_else(|| {
                CuError::from(format!(
                    "ZenohBridge: Unsupported wire_format '{raw}', expected bincode/json/cbor"
                ))
            });
        }
        Ok(WireFormat::Bincode)
    }

    fn channel_route<Id: Copy + core::fmt::Debug>(
        channel: &BridgeChannelConfig<Id>,
    ) -> CuResult<String> {
        channel
            .effective_route()
            .map(|route| route.into_owned())
            .ok_or_else(|| {
                let id = channel.channel.id;
                CuError::from(format!("ZenohBridge: Missing route for channel {:?}", id))
            })
    }

    fn channel_wire_format<Id: Copy>(
        channel: &BridgeChannelConfig<Id>,
        default: WireFormat,
    ) -> CuResult<WireFormat> {
        if let Some(config) = channel.config.as_ref()
            && let Some(raw) = config.get::<String>("wire_format")?
        {
            return WireFormat::parse(&raw).ok_or_else(|| {
                CuError::from(format!(
                    "ZenohBridge: Unsupported wire_format '{raw}', expected bincode/json/cbor"
                ))
            });
        }
        Ok(default)
    }

    fn find_tx_channel_mut(
        channels: &mut [ZenohTxChannel<Tx::Id>],
        id: Tx::Id,
    ) -> Option<&mut ZenohTxChannel<Tx::Id>> {
        channels.iter_mut().find(|channel| channel.id == id)
    }

    fn find_rx_channel(
        channels: &[ZenohRxChannel<Rx::Id, MEMBERSHIP_BYTES>],
        id: Rx::Id,
    ) -> Option<&ZenohRxChannel<Rx::Id, MEMBERSHIP_BYTES>> {
        channels.iter().find(|channel| channel.id == id)
    }

    /// Decode contiguous buffers directly and fragmented buffers through Zenoh's borrowed reader.
    /// Never flatten a bincode sample into a temporary allocation.
    fn decode_bincode<Decoded: bincode::Decode<()>>(
        bytes: &ZBytes,
        decode_error: &'static str,
        trailing_error: &'static str,
    ) -> CuResult<Decoded> {
        let config = bincode::config::standard().with_limit::<DECODE_LIMIT>();
        let first = bytes.slices().next().unwrap_or_default();
        let (decoded, remaining) = if first.len() == bytes.len() {
            let (decoded, consumed) = bincode::decode_from_slice(first, config)
                .map_err(|e| CuError::new_with_cause(decode_error, e))?;
            (decoded, first.len() - consumed)
        } else {
            let mut reader = bytes.reader();
            let decoded = bincode::decode_from_std_read(&mut reader, config)
                .map_err(|e| CuError::new_with_cause(decode_error, e))?;
            (decoded, reader.remaining())
        };
        if remaining != 0 {
            return Err(CuError::from(trailing_error));
        }
        Ok(decoded)
    }

    /// Decodes the payload according to the specified wire format. Owned payload fields may allocate.
    fn decode_payload<Payload: CuMsgPayload>(
        wire_format: WireFormat,
        bytes: &ZBytes,
    ) -> CuResult<Payload> {
        match wire_format {
            WireFormat::Bincode => Self::decode_bincode(
                bytes,
                "ZenohBridge: bincode decode failed",
                "ZenohBridge: trailing bytes in bincode payload",
            ),
            WireFormat::Json => serde_json::from_slice(bytes.to_bytes().as_ref())
                .map_err(|e| CuError::new_with_cause("ZenohBridge: json decode failed", e)),
            WireFormat::Cbor => minicbor_serde::from_slice(bytes.to_bytes().as_ref())
                .map_err(|e| CuError::new_with_cause("ZenohBridge: cbor decode failed", e)),
        }
    }

    /// Drain at most `slots.len()` samples in subscriber order without waiting.
    /// Only the returned prefix is valid. Each slot retains its own origin and ToV,
    /// including metadata-only samples. An error consumes the offending sample
    /// and any preceding samples. Remaining samples stay in the subscriber queue.
    pub fn receive_batch<'a, P: CuMsgPayload>(
        &self,
        ctx: &CuContext,
        channel: &'static BridgeChannel<Rx::Id, P>,
        slots: &'a mut [CuMsg<P>],
    ) -> CuResult<&'a [CuMsg<P>]>
    where
        Rx::Id: core::fmt::Debug,
    {
        let rx = self.receiver(ctx, channel.id())?;
        let mut count = 0;
        for slot in slots.iter_mut() {
            if !Self::read_one(rx, ctx, slot)? {
                break;
            }
            count += 1;
        }
        Ok(&slots[..count])
    }

    fn receiver(
        &self,
        ctx: &CuContext,
        id: Rx::Id,
    ) -> CuResult<&ZenohRxChannel<Rx::Id, MEMBERSHIP_BYTES>>
    where
        Rx::Id: core::fmt::Debug,
    {
        let runtime_ctx = self
            .ctx
            .as_ref()
            .ok_or_else(|| CuError::from("ZenohBridge: Context not initialized"))?;
        debug_assert_eq!(runtime_ctx.local_subsystem_code, ctx.subsystem_code());
        debug_assert_eq!(runtime_ctx.local_instance_id, ctx.instance_id());
        Self::find_rx_channel(&runtime_ctx.rx_channels, id)
            .ok_or_else(|| CuError::from(format!("ZenohBridge: Unknown Rx channel {:?}", id)))
    }

    fn read_one<P: CuMsgPayload>(
        rx_channel: &ZenohRxChannel<Rx::Id, MEMBERSHIP_BYTES>,
        ctx: &CuContext,
        msg: &mut CuMsg<P>,
    ) -> CuResult<bool> {
        let sample = match &rx_channel.subscriber {
            #[cfg(feature = "membership")]
            ZenohSubscriber::Membership(m) => return m.receive(ctx, msg),
            ZenohSubscriber::Fifo(s) => s.try_recv(),
            ZenohSubscriber::Ring(s) => s.try_recv(),
        }
        .map_err(|e| CuError::from(format!("ZenohBridge: receive failed: {e}")))?;
        if let Some(sample) = sample {
            let attachment = sample
                .attachment()
                .map(Self::decode_attachment)
                .transpose()?;
            Self::apply_sample(
                msg,
                rx_channel.wire_format,
                sample.payload(),
                attachment,
                ctx.now(),
            )?;
            Ok(true)
        } else {
            Ok(false)
        }
    }

    /// Decodes metadata directly from the sample's buffers, without allocation or flattening.
    fn decode_attachment(bytes: &ZBytes) -> CuResult<CopperBridgeAttachment> {
        Self::decode_bincode(
            bytes,
            "ZenohBridge: attachment decode failed",
            "ZenohBridge: trailing bytes in attachment",
        )
    }

    /// Fills `msg` from a received sample body and its decoded attachment. `process_time` is left
    /// alone: the runtime stamps it around `receive`.
    fn apply_sample<Payload: CuMsgPayload>(
        msg: &mut CuMsg<Payload>,
        wire_format: WireFormat,
        body: &ZBytes,
        attachment: Option<CopperBridgeAttachment>,
        now: CuTime,
    ) -> CuResult<()> {
        match attachment {
            Some(attachment) => {
                if attachment.has_payload {
                    msg.set_payload(Self::decode_payload(wire_format, body)?);
                } else {
                    if !body.is_empty() {
                        return Err(CuError::from("ZenohBridge: payload-less sample has a body"));
                    }
                    msg.clear_payload();
                }
                msg.tov = attachment.tov;
                msg.metadata.set_origin(CuMsgOrigin {
                    subsystem_code: attachment.subsystem_code,
                    instance_id: attachment.instance_id,
                    cl_id: attachment.cl_id,
                });
            }
            None => {
                msg.set_payload(Self::decode_payload(wire_format, body)?);
                msg.tov = Tov::Time(now);
                msg.metadata.clear_origin();
            }
        }
        Ok(())
    }
}

impl<Tx, Rx, const DECODE_LIMIT: usize, const MEMBERSHIP_BYTES: usize> CuBridge
    for ZenohBridge<Tx, Rx, DECODE_LIMIT, MEMBERSHIP_BYTES>
where
    Tx: BridgeChannelSet + 'static,
    Rx: BridgeChannelSet + 'static,
    Tx::Id: core::fmt::Debug + Send + Sync + 'static,
    Rx::Id: core::fmt::Debug + Send + Sync + 'static,
{
    type Tx = Tx;
    type Rx = Rx;
    type Resources<'r> = ();

    fn new(
        config: Option<&ComponentConfig>,
        tx_channels: &[BridgeChannelConfig<<Self::Tx as BridgeChannelSet>::Id>],
        rx_channels: &[BridgeChannelConfig<<Self::Rx as BridgeChannelSet>::Id>],
        _resources: Self::Resources<'_>,
    ) -> CuResult<Self>
    where
        Self: Sized,
    {
        let session_config = Self::parse_session_config(config)?;
        let default_wire_format = Self::parse_default_wire_format(config)?;

        let mut tx_cfgs = Vec::with_capacity(tx_channels.len());
        for channel in tx_channels {
            let route = Self::channel_route(channel)?;
            let wire_format = Self::channel_wire_format(channel, default_wire_format)?;
            #[cfg(feature = "membership")]
            if channel
                .config
                .as_ref()
                .is_some_and(|cfg| cfg.keys().any(|key| key == "membership"))
            {
                return Err("ZenohBridge: membership is an Rx-only setting".into());
            }
            // REFUSED on Tx rather than ignored: `queue_mode` on the sending side reads like it
            // bounds the publisher and does nothing at all, which is the kind of config that
            // looks applied for months.
            if let Some(config) = channel.config.as_ref()
                && config.get::<String>("queue_mode")?.is_some()
            {
                return Err(CuError::from(
                    "ZenohBridge: queue_mode is an Rx-only setting, but it was set on a Tx channel"
                        .to_string(),
                ));
            }
            tx_cfgs.push(ZenohChannelConfig {
                addressing: Addressing::Broadcast,
                id: channel.channel.id,
                route,
                wire_format,
                queue: RxQueueConfig::Fifo,
            });
        }

        let mut rx_cfgs = Vec::with_capacity(rx_channels.len());
        for channel in rx_channels {
            let route = Self::channel_route(channel)?;
            let wire_format = Self::channel_wire_format(channel, default_wire_format)?;
            let queue = RxQueueConfig::from_config(channel.config.as_ref())?;
            #[cfg(feature = "membership")]
            if matches!(queue, RxQueueConfig::Membership(_))
                && (route.is_empty() || route.contains('*') || route.contains("{instance_id}"))
            {
                return Err("ZenohBridge: membership requires a concrete group prefix".into());
            }
            rx_cfgs.push(ZenohChannelConfig {
                addressing: Addressing::Broadcast,
                id: channel.channel.id,
                route,
                wire_format,
                queue,
            });
        }

        Ok(Self {
            session_config,
            shared_sessions: None,
            tx_channels: tx_cfgs,
            rx_channels: rx_cfgs,
            ctx: None,
        })
    }

    fn start(&mut self, ctx: &CuContext) -> CuResult<()> {
        let owned = if self.shared_sessions.is_none() {
            Some(
                zenoh::Wait::wait(zenoh::open(self.session_config.clone()))
                    .map_err(cu_error_map("ZenohBridge: Failed to open session"))?,
            )
        } else {
            None
        };
        let (tx, rx) = match (&self.shared_sessions, &owned) {
            (Some((tx, rx)), _) => (tx, rx),
            (None, Some(session)) => (session, session),
            _ => return Err(CuError::from("ZenohBridge: missing session")),
        };

        let mut tx_channels = Vec::with_capacity(self.tx_channels.len());
        for channel in &self.tx_channels {
            let publisher = Publisher::start(tx, channel, ctx.instance_id())?;
            tx_channels.push(ZenohTxChannel {
                id: channel.id,
                publisher,
                wire_format: channel.wire_format,
            });
        }

        let mut rx_channels = Vec::with_capacity(self.rx_channels.len());
        let mut groups = Vec::new();
        for channel in &self.rx_channels {
            let (key_expr, group) = channel.addressing.rx_routes(&channel.route, ctx)?;
            let subscriber = match channel.queue {
                #[cfg(feature = "membership")]
                RxQueueConfig::Membership(role) => {
                    ZenohSubscriber::Membership(Box::new(membership::Membership::start(
                        tx,
                        rx,
                        key_expr.as_str(),
                        ctx.instance_id(),
                        role,
                    )?))
                }
                RxQueueConfig::Fifo => ZenohSubscriber::Fifo(subscribe(
                    rx,
                    key_expr,
                    group,
                    zenoh::handlers::DefaultHandler::default(),
                    &mut groups,
                )?),
                RxQueueConfig::Ring { size } => ZenohSubscriber::Ring(subscribe(
                    rx,
                    key_expr,
                    group,
                    zenoh::handlers::RingChannel::new(size),
                    &mut groups,
                )?),
            };
            rx_channels.push(ZenohRxChannel {
                id: channel.id,
                subscriber,
                wire_format: channel.wire_format,
            });
        }

        self.ctx = Some(ZenohContext {
            session: owned,
            local_subsystem_code: ctx.subsystem_code(),
            local_instance_id: ctx.instance_id(),
            tx_channels,
            rx_channels,
            groups,
        });
        Ok(())
    }

    fn send<'a, Payload>(
        &mut self,
        ctx: &CuContext,
        channel: &'static BridgeChannel<<Self::Tx as BridgeChannelSet>::Id, Payload>,
        msg: &CuMsg<Payload>,
    ) -> CuResult<()>
    where
        Payload: CuMsgPayload + 'a,
    {
        let runtime_ctx = self
            .ctx
            .as_mut()
            .ok_or_else(|| CuError::from("ZenohBridge: Context not initialized"))?;
        debug_assert_eq!(runtime_ctx.local_subsystem_code, ctx.subsystem_code());
        debug_assert_eq!(runtime_ctx.local_instance_id, ctx.instance_id());
        let tx_channel = Self::find_tx_channel_mut(&mut runtime_ctx.tx_channels, channel.id())
            .ok_or_else(|| {
                CuError::from(format!(
                    "ZenohBridge: Unknown Tx channel {:?}",
                    channel.id()
                ))
            })?;

        let Publisher::Broadcast(publisher) = &tx_channel.publisher else {
            return Err("ZenohBridge: addressed channel requires a transmit batch".into());
        };
        let encoded = match msg.payload() {
            Some(payload) => encode_payload(tx_channel.wire_format, payload)?,
            None => Vec::new(),
        };
        let attachment = encode_attachment(ctx, msg)?;
        zenoh::Wait::wait(
            publisher
                .put(encoded)
                .encoding(tx_channel.wire_format.encoding())
                .attachment(attachment),
        )
        .map_err(cu_error_map("ZenohBridge: Failed to publish"))?;
        Ok(())
    }

    fn receive<'a, Payload>(
        &mut self,
        ctx: &CuContext,
        channel: &'static BridgeChannel<<Self::Rx as BridgeChannelSet>::Id, Payload>,
        msg: &mut CuMsg<Payload>,
    ) -> CuResult<()>
    where
        Payload: CuMsgPayload + 'a,
    {
        let rx = self.receiver(ctx, channel.id())?;
        if !Self::read_one(rx, ctx, msg)? {
            msg.tov = Tov::Time(ctx.now());
            msg.clear_payload();
            msg.metadata.clear_origin();
        }
        Ok(())
    }

    fn stop(&mut self, _ctx: &CuContext) -> CuResult<()> {
        if let Some(ZenohContext {
            session,
            tx_channels,
            rx_channels,
            groups,
            ..
        }) = self.ctx.take()
        {
            for channel in tx_channels {
                if let Publisher::Broadcast(publisher) = channel.publisher {
                    zenoh::Wait::wait(publisher.undeclare())
                        .map_err(cu_error_map("ZenohBridge: Failed to undeclare publisher"))?;
                }
            }
            for group in groups {
                zenoh::Wait::wait(group.undeclare()).map_err(cu_error_map(
                    "ZenohBridge: Failed to undeclare group subscriber",
                ))?;
            }
            for channel in rx_channels {
                match channel.subscriber {
                    #[cfg(feature = "membership")]
                    ZenohSubscriber::Membership(m) => m.stop()?,
                    ZenohSubscriber::Fifo(s) => zenoh::Wait::wait(s.undeclare())
                        .map_err(cu_error_map("ZenohBridge: Failed to undeclare subscriber"))?,
                    ZenohSubscriber::Ring(s) => zenoh::Wait::wait(s.undeclare())
                        .map_err(cu_error_map("ZenohBridge: Failed to undeclare subscriber"))?,
                }
            }
            if let Some(session) = session {
                zenoh::Wait::wait(session.close())
                    .map_err(cu_error_map("ZenohBridge: Failed to close session"))?;
            }
        }
        Ok(())
    }
}
/// Encodes the payload according to the specified wire format.
fn encode_payload<Payload: CuMsgPayload>(
    wire_format: WireFormat,
    payload: &Payload,
) -> CuResult<Vec<u8>> {
    match wire_format {
        WireFormat::Bincode => bincode::encode_to_vec(payload, bincode::config::standard())
            .map_err(|e| CuError::new_with_cause("ZenohBridge: bincode encode failed", e)),
        WireFormat::Json => serde_json::to_vec(payload)
            .map_err(|e| CuError::new_with_cause("ZenohBridge: json encode failed", e)),
        WireFormat::Cbor => minicbor_serde::to_vec(payload)
            .map_err(|e| CuError::new_with_cause("ZenohBridge: cbor encode failed", e)),
    }
}
/// Encodes the attachment for the given context and message.
fn encode_attachment<Payload: CuMsgPayload>(
    ctx: &CuContext,
    msg: &CuMsg<Payload>,
) -> CuResult<Vec<u8>> {
    bincode::encode_to_vec(
        CopperBridgeAttachment {
            subsystem_code: ctx.subsystem_code(),
            instance_id: ctx.instance_id(),
            cl_id: ctx.cl_id(),
            tov: msg.tov,
            has_payload: msg.payload().is_some(),
        },
        bincode::config::standard(),
    )
    .map_err(|e| CuError::new_with_cause("ZenohBridge: attachment encode failed", e))
}

fn cu_error(msg: &str, error: ZenohError) -> CuError {
    CuError::from(format!("{msg}: {error}"))
}

fn cu_error_map(msg: &str) -> impl FnOnce(ZenohError) -> CuError + '_ {
    move |e| cu_error(msg, e)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn routes_resolve_the_local_instance_and_preserve_wildcards() {
        assert_eq!(instance_route("show/{instance_id}/cmd", 0), "show/0/cmd");
        assert_eq!(
            instance_route("position/{instance_id}", 199),
            "position/199"
        );
        assert_eq!(instance_route("position/*", 42), "position/*");
        assert_eq!(
            instance_route("a/{instance_id}/{instance_id}", u32::MAX),
            "a/4294967295/4294967295"
        );
    }

    tx_channels! { struct BatchTx : BatchTxId { data => u32 = "batch/data", } }
    rx_channels! { struct BatchRx : BatchRxId { data => u32 = "batch/*", } }

    #[test]
    fn batch_preserves_order_empty_messages_origins_and_backlog() {
        let ctx = CuContext::builder(RobotClock::new())
            .instance_id(42)
            .cl_id(7)
            .build();
        let mut config = ComponentConfig::default();
        config.set(
            "zenoh_config_json",
            r#"{scouting:{multicast:{enabled:false}},listen:{endpoints:["tcp/127.0.0.1:0"]}}"#
                .to_string(),
        );
        let mut queue = ComponentConfig::default();
        queue.set("ring_size", 4u32);
        let mut bridge = ZenohBridge::<BatchTx, BatchRx>::new(
            Some(&config),
            &[BridgeChannelConfig::from_static(&BatchTx::DATA, None, None)],
            &[BridgeChannelConfig::from_static(
                &BatchRx::DATA,
                None,
                Some(queue),
            )],
            (),
        )
        .unwrap();
        bridge.start(&ctx).unwrap();
        let mut slots = [CuMsg::<u32>::default(), CuMsg::<u32>::default()];
        for payload in [Some(1), None, Some(3)] {
            let mut msg = CuMsg::default();
            if let Some(value) = payload {
                msg.set_payload(value);
            }
            bridge.send(&ctx, &BatchTx::DATA, &msg).unwrap();
        }
        assert!(
            bridge
                .receive_batch(&ctx, &BatchRx::DATA, &mut [])
                .unwrap()
                .is_empty()
        );
        let batch = bridge
            .receive_batch(&ctx, &BatchRx::DATA, &mut slots)
            .unwrap();
        assert_eq!(batch.len(), 2);
        assert_eq!(batch[0].payload(), Some(&1));
        assert!(batch[1].payload().is_none());
        for msg in batch {
            let origin = msg.metadata.origin.as_ref().unwrap();
            assert_eq!((origin.instance_id, origin.cl_id), (42, 7));
        }
        let batch = bridge
            .receive_batch(&ctx, &BatchRx::DATA, &mut slots)
            .unwrap();
        assert_eq!(batch.len(), 1);
        assert_eq!(batch[0].payload(), Some(&3));
        assert!(
            bridge
                .receive_batch(&ctx, &BatchRx::DATA, &mut slots)
                .unwrap()
                .is_empty()
        );
        bridge.stop(&ctx).unwrap();
    }

    type TestBridge = ZenohBridge<CuNoBridgeChannels, CuNoBridgeChannels>;

    // Existing slice fixtures become owned Zenoh buffers outside the measured receive path.
    fn decode_payload<Payload: CuMsgPayload>(
        format: WireFormat,
        bytes: &[u8],
    ) -> CuResult<Payload> {
        TestBridge::decode_payload(format, &ZBytes::from(bytes))
    }

    fn decode_attachment(bytes: &[u8]) -> CuResult<CopperBridgeAttachment> {
        TestBridge::decode_attachment(&ZBytes::from(bytes))
    }

    fn apply_sample<Payload: CuMsgPayload>(
        msg: &mut CuMsg<Payload>,
        format: WireFormat,
        body: &[u8],
        attachment: Option<CopperBridgeAttachment>,
        now: CuTime,
    ) -> CuResult<()> {
        TestBridge::apply_sample(msg, format, &ZBytes::from(body), attachment, now)
    }

    fn fragmented(bytes: &[u8], split: usize) -> ZBytes {
        let mut writer = ZBytes::writer();
        writer.append(ZBytes::from(&bytes[..split]));
        writer.append(ZBytes::from(&bytes[split..]));
        writer.finish()
    }

    #[test]
    fn test_bincode_decode_limit_on_contiguous_and_fragmented_samples() {
        type SmallBridge = ZenohBridge<CuNoBridgeChannels, CuNoBridgeChannels, 32>;
        // Four u64 elements plus the length claim 40 bytes of decode budget.
        let values = vec![0u64; 4];
        let bytes = encode_payload(WireFormat::Bincode, &values).unwrap();
        let split = fragmented(&bytes, 1);
        for body in [ZBytes::from(bytes), split] {
            assert_eq!(
                TestBridge::decode_payload::<Vec<u64>>(WireFormat::Bincode, &body).unwrap(),
                values
            );
            let err =
                SmallBridge::decode_payload::<Vec<u64>>(WireFormat::Bincode, &body).unwrap_err();
            assert!(matches!(
                err.cause().and_then(|cause| cause.downcast_ref()),
                Some(bincode::error::DecodeError::LimitExceeded)
            ));
        }
    }

    #[test]
    fn test_custom_decode_limit_applies_to_attachments() {
        type SmallBridge = ZenohBridge<CuNoBridgeChannels, CuNoBridgeChannels, 8>;
        let attachment = copper_attachment(true);
        let bytes = bincode::encode_to_vec(attachment, bincode::config::standard()).unwrap();
        let split = fragmented(&bytes, 1);
        for metadata in [ZBytes::from(bytes), split] {
            assert_eq!(
                TestBridge::decode_attachment(&metadata).unwrap(),
                attachment
            );
            let err = SmallBridge::decode_attachment(&metadata).unwrap_err();
            assert!(matches!(
                err.cause().and_then(|cause| cause.downcast_ref()),
                Some(bincode::error::DecodeError::LimitExceeded)
            ));
        }
    }

    #[test]
    fn test_fragmented_bincode_receive_avoids_temporary_allocations() {
        let payload = u64::MAX;
        let body = bincode::encode_to_vec(payload, bincode::config::standard()).unwrap();
        let attachment = copper_attachment(true);
        let metadata = bincode::encode_to_vec(attachment, bincode::config::standard()).unwrap();
        let mut msg = CuMsg::<u64>::default();

        // With cu29/memory_monitoring, prove the installed counter sees an actual allocation.
        if cu29::monitoring::global_allocated_bytes().is_some() {
            let probe = cu29::monitoring::ScopedAllocCounter::new();
            let allocation = std::hint::black_box(Box::new(payload));
            assert!(probe.allocated() > 0);
            drop(allocation);
        }

        for split in 1..body.len() {
            let body = fragmented(&body, split);
            for meta_split in 1..metadata.len() {
                let metadata = fragmented(&metadata, meta_split);
                let allocations = cu29::monitoring::ScopedAllocCounter::new();
                let decoded = TestBridge::decode_attachment(&metadata).unwrap();
                TestBridge::apply_sample(
                    &mut msg,
                    WireFormat::Bincode,
                    &body,
                    Some(decoded),
                    CuTime::MIN,
                )
                .unwrap();
                assert_eq!(allocations.allocated(), 0);
                assert_eq!(msg.payload(), Some(&payload));
                assert_eq!(msg.tov, attachment.tov);
            }
        }
    }

    #[test]
    fn test_fragmented_buffers_preserve_decode_errors() {
        let mut bytes =
            bincode::encode_to_vec(copper_attachment(true), bincode::config::standard()).unwrap();
        bytes.push(0);
        for split in 1..bytes.len() {
            assert!(TestBridge::decode_attachment(&fragmented(&bytes, split)).is_err());
        }
        bytes.pop();
        bytes.pop();
        for split in 1..bytes.len() {
            assert!(TestBridge::decode_attachment(&fragmented(&bytes, split)).is_err());
        }
        let mut body = encode_payload(WireFormat::Bincode, &u64::MAX).unwrap();
        body.push(0);
        for split in 1..body.len() {
            assert!(
                TestBridge::decode_payload::<u64>(WireFormat::Bincode, &fragmented(&body, split))
                    .is_err()
            );
        }
    }

    fn config_with(pairs: &[(&str, &str)]) -> ComponentConfig {
        let mut cfg = ComponentConfig::default();
        for (k, v) in pairs {
            cfg.set(k, v.to_string());
        }
        cfg
    }

    /// Latest-wins is the default: unbounded staleness is silent, a drop is not.
    #[test]
    fn an_absent_config_is_a_ring_of_one() {
        assert_eq!(
            RxQueueConfig::from_config(None).unwrap(),
            RxQueueConfig::Ring { size: 1 }
        );
    }

    #[test]
    fn a_config_without_queue_mode_is_a_ring_of_one() {
        let cfg = config_with(&[("wire_format", "json")]);
        assert_eq!(
            RxQueueConfig::from_config(Some(&cfg)).unwrap(),
            RxQueueConfig::Ring { size: 1 }
        );
    }

    /// `ring_size` alone is enough — it used to be read only under an explicit `queue_mode`,
    /// so a channel asking for a depth of 8 got a fifo and no diagnostic.
    #[test]
    fn ring_size_alone_sets_the_depth() {
        let mut cfg = ComponentConfig::default();
        cfg.set("ring_size", 8u32);
        assert_eq!(
            RxQueueConfig::from_config(Some(&cfg)).unwrap(),
            RxQueueConfig::Ring { size: 8 }
        );
    }

    /// Fifo is still reachable, and only by asking for it.
    #[test]
    fn fifo_must_be_spelled_out() {
        let cfg = config_with(&[("queue_mode", "fifo")]);
        assert_eq!(
            RxQueueConfig::from_config(Some(&cfg)).unwrap(),
            RxQueueConfig::Fifo
        );
    }

    /// The default depth is 1 — latest-wins — because that is what a sensor stream wants and
    /// because any larger default would reintroduce the staleness this option exists to remove.
    #[test]
    fn ring_defaults_to_a_depth_of_one() {
        let cfg = config_with(&[("queue_mode", "ring")]);
        assert_eq!(
            RxQueueConfig::from_config(Some(&cfg)).unwrap(),
            RxQueueConfig::Ring { size: 1 }
        );
    }

    #[test]
    fn ring_size_is_honoured() {
        let mut cfg = ComponentConfig::default();
        cfg.set("queue_mode", "ring".to_string());
        cfg.set("ring_size", 8u32);
        assert_eq!(
            RxQueueConfig::from_config(Some(&cfg)).unwrap(),
            RxQueueConfig::Ring { size: 8 }
        );
    }

    /// `RingChannel::new(0)` panics inside zenoh at declare time, which is a bewildering place
    /// for a typo in a RON to surface.
    #[test]
    fn a_zero_ring_size_is_refused_at_config_time() {
        let mut cfg = ComponentConfig::default();
        cfg.set("queue_mode", "ring".to_string());
        cfg.set("ring_size", 0u32);
        let err = RxQueueConfig::from_config(Some(&cfg)).unwrap_err();
        assert!(
            err.to_string().contains("ring_size"),
            "the error must name the key the operator got wrong, got: {err}"
        );
    }

    #[derive(
        Debug,
        Default,
        Clone,
        PartialEq,
        bincode::Encode,
        bincode::Decode,
        Serialize,
        Deserialize,
        Reflect,
    )]
    struct TestPayload {
        seq: u64,
        note: String,
    }

    fn test_payload() -> TestPayload {
        TestPayload {
            seq: 7,
            note: "hi".to_string(),
        }
    }

    fn copper_attachment(has_payload: bool) -> CopperBridgeAttachment {
        CopperBridgeAttachment {
            subsystem_code: 3,
            instance_id: 2,
            cl_id: 41,
            tov: Tov::Time(CuTime::from_nanos(1_000)),
            has_payload,
        }
    }

    #[test]
    fn the_body_is_the_bare_payload_in_every_wire_format() {
        for wire_format in [WireFormat::Bincode, WireFormat::Json, WireFormat::Cbor] {
            let bytes = encode_payload(wire_format, &test_payload()).unwrap();
            let decoded: TestPayload = decode_payload(wire_format, &bytes).unwrap();
            assert_eq!(decoded, test_payload(), "{wire_format:?}");
        }
        let json = encode_payload(WireFormat::Json, &test_payload()).unwrap();
        assert_eq!(json, br#"{"seq":7,"note":"hi"}"#);
    }

    /// What a non-Copper publisher sends: plain JSON, no attachment.
    #[test]
    fn a_sample_without_attachment_is_stamped_at_receive_time() {
        let mut msg = CuMsg::<TestPayload>::default();
        msg.metadata.set_origin(CuMsgOrigin {
            subsystem_code: 9,
            instance_id: 9,
            cl_id: 9,
        });
        let now = CuTime::from_nanos(5_000);
        apply_sample(
            &mut msg,
            WireFormat::Json,
            br#"{"seq":7,"note":"hi"}"#,
            None,
            now,
        )
        .unwrap();
        assert_eq!(msg.payload(), Some(&test_payload()));
        assert_eq!(msg.tov, Tov::Time(now));
        assert!(msg.metadata.origin.is_none());
    }

    #[test]
    fn an_attachment_restores_the_sender_tov_and_origin() {
        let mut msg = CuMsg::<TestPayload>::default();
        msg.metadata.process_time.start = CuTime::from_nanos(4_000).into();
        let body = encode_payload(WireFormat::Bincode, &test_payload()).unwrap();
        apply_sample(
            &mut msg,
            WireFormat::Bincode,
            &body,
            Some(copper_attachment(true)),
            CuTime::from_nanos(5_000),
        )
        .unwrap();
        assert_eq!(msg.payload(), Some(&test_payload()));
        assert_eq!(msg.tov, Tov::Time(CuTime::from_nanos(1_000)));
        let origin = msg.metadata.origin.unwrap();
        assert_eq!(
            (origin.subsystem_code, origin.instance_id, origin.cl_id),
            (3, 2, 41)
        );
        assert_eq!(
            Option::<CuTime>::from(msg.metadata.process_time.start),
            Some(CuTime::from_nanos(4_000)),
            "process_time is stamped locally by the runtime and must not be overwritten"
        );
    }

    /// `[publish_empty]` sends an empty body flagged as payload-less.
    #[test]
    fn an_attachment_without_payload_clears_the_payload() {
        let mut msg = CuMsg::<TestPayload>::new(Some(test_payload()));
        apply_sample(
            &mut msg,
            WireFormat::Json,
            &[],
            Some(copper_attachment(false)),
            CuTime::from_nanos(5_000),
        )
        .unwrap();
        assert!(msg.payload().is_none());
        assert_eq!(msg.tov, Tov::Time(CuTime::from_nanos(1_000)));
    }

    #[test]
    fn the_attachment_round_trips() {
        let bytes =
            bincode::encode_to_vec(copper_attachment(true), bincode::config::standard()).unwrap();
        assert_eq!(decode_attachment(&bytes).unwrap(), copper_attachment(true));
    }

    #[test]
    fn test_attachment_rejects_truncated_and_trailing_bytes() {
        let bytes =
            bincode::encode_to_vec(copper_attachment(true), bincode::config::standard()).unwrap();
        for end in 0..bytes.len() {
            assert!(decode_attachment(&bytes[..end]).is_err());
        }
        let mut trailing = bytes;
        trailing.push(0);
        assert!(decode_attachment(&trailing).is_err());
    }

    #[test]
    fn test_zero_sized_payload_is_distinct_from_absent_payload() {
        let mut msg = CuMsg::<()>::default();
        for has_payload in [true, false] {
            apply_sample(
                &mut msg,
                WireFormat::Bincode,
                &[],
                Some(copper_attachment(has_payload)),
                CuTime::from_nanos(5_000),
            )
            .unwrap();
            assert_eq!(msg.payload().is_some(), has_payload);
        }
        // An unattached third-party bincode unit payload is also valid.
        apply_sample(&mut msg, WireFormat::Bincode, &[], None, CuTime::MIN).unwrap();
        assert_eq!(msg.payload(), Some(&()));
    }

    #[test]
    fn test_all_tov_variants_survive_every_wire_format() {
        for tov in [
            Tov::None,
            Tov::Time(CuTime::MAX),
            Tov::Range(CuTimeRange {
                start: CuTime::from_nanos(1_000),
                end: CuTime::from_nanos(2_000),
            }),
        ] {
            let attachment = CopperBridgeAttachment {
                tov,
                ..copper_attachment(true)
            };
            let bytes = bincode::encode_to_vec(attachment, bincode::config::standard()).unwrap();
            for format in [WireFormat::Bincode, WireFormat::Json, WireFormat::Cbor] {
                let mut msg = CuMsg::<TestPayload>::default();
                let body = encode_payload(format, &test_payload()).unwrap();
                apply_sample(
                    &mut msg,
                    format,
                    &body,
                    Some(decode_attachment(&bytes).unwrap()),
                    CuTime::MIN,
                )
                .unwrap();
                assert_eq!(msg.tov, tov);
            }
        }
    }

    #[test]
    fn test_third_party_attachment_layout_has_no_version_byte() {
        // Same standard-bincode layout as the Python example: origin, Time(1000), present.
        let bytes = [3, 2, 41, 1, 251, 232, 3, 1];
        assert_eq!(decode_attachment(&bytes).unwrap(), copper_attachment(true));
        let mut msg = CuMsg::<TestPayload>::default();
        apply_sample(
            &mut msg,
            WireFormat::Json,
            br#"{"seq":7,"note":"hi"}"#,
            Some(decode_attachment(&bytes).unwrap()),
            CuTime::MIN,
        )
        .unwrap();
        assert_eq!(msg.tov, Tov::Time(CuTime::from_nanos(1_000)));
    }

    #[test]
    fn test_malformed_sample_leaves_message_unchanged() {
        let mut msg = CuMsg::<TestPayload>::new(Some(test_payload()));
        msg.tov = Tov::Time(CuTime::from_nanos(123));
        let before = serde_json::to_vec(&msg).unwrap();
        for (format, body, attachment) in [
            (
                WireFormat::Json,
                b"invalid".as_slice(),
                Some(copper_attachment(true)),
            ),
            (WireFormat::Json, b"invalid".as_slice(), None),
            (
                WireFormat::Json,
                b"unexpected".as_slice(),
                Some(copper_attachment(false)),
            ),
        ] {
            assert!(apply_sample(&mut msg, format, body, attachment, CuTime::MIN).is_err());
            assert_eq!(serde_json::to_vec(&msg).unwrap(), before);
        }
        let mut body = encode_payload(WireFormat::Bincode, &test_payload()).unwrap();
        body.push(0);
        assert!(decode_payload::<TestPayload>(WireFormat::Bincode, &body).is_err());
    }

    /// A misspelling must not silently fall back to `fifo`: that is the exact failure this
    /// option exists to make impossible, arriving through the config instead of the default.
    #[test]
    fn an_unknown_queue_mode_is_an_error_not_a_fallback() {
        let cfg = config_with(&[("queue_mode", "rng")]);
        let err = RxQueueConfig::from_config(Some(&cfg)).unwrap_err();
        assert!(
            err.to_string().contains("rng"),
            "the error must quote the value it rejected, got: {err}"
        );
    }
}
