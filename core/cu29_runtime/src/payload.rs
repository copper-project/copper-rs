//! Copper-friendly payload helpers used in task messages and task-local caches.
//!
//! Payload types need to stay compatible with Copper's preallocated message buffers,
//! deterministic logging, and `no_std` targets. This module therefore focuses on
//! fixed-capacity containers and explicit state-transition payloads such as
//! [`CuLatchedStateUpdate`] and [`CuLatchedState`].
//!
//! A latched state is useful when a value changes rarely, but consumers still need a
//! deterministic view of it during live execution, logging, and replay. Producers send
//! updates with [`CuLatchedStateUpdate`], and each consumer keeps its own local cache in
//! [`CuLatchedState`].
use crate::reflect::Reflect;
use arrayvec::ArrayVec;
#[cfg(feature = "reflect")]
use bevy_reflect;
use bincode::BorrowDecode;
use bincode::de::{BorrowDecoder, Decoder};
use bincode::enc::Encoder;
use bincode::error::{DecodeError, EncodeError};
use bincode::{Decode, Encode};
use serde_derive::{Deserialize, Serialize};

#[cfg(not(feature = "std"))]
pub use alloc::format;
#[cfg(not(feature = "std"))]
pub use alloc::vec::Vec;

/// Copper friendly wrapper for a fixed size array.
/// `T: Clone` is required because this type derives `Reflect`, and
/// the reflection path requires the reflected value to be cloneable.
#[derive(Clone, Debug, Default, Serialize, Deserialize, Reflect)]
#[reflect(opaque, from_reflect = false, no_field_bounds)]
pub struct CuArray<T: Clone, const N: usize> {
    inner: ArrayVec<T, N>,
}

impl<T: Clone, const N: usize> CuArray<T, N> {
    pub fn new() -> Self {
        Self {
            inner: ArrayVec::new(),
        }
    }

    pub fn fill_from_iter<I>(&mut self, iter: I)
    where
        I: IntoIterator<Item = T>,
    {
        self.inner.clear(); // Clear existing data
        for value in iter.into_iter().take(N) {
            self.inner.push(value);
        }
    }

    pub fn len(&self) -> usize {
        self.inner.len()
    }

    pub fn is_empty(&self) -> bool {
        self.inner.len() == 0
    }

    pub fn as_slice(&self) -> &[T] {
        &self.inner
    }

    pub fn capacity(&self) -> usize {
        N
    }
}

impl<T, const N: usize> Encode for CuArray<T, N>
where
    T: Encode + Clone,
{
    fn encode<E: Encoder>(&self, encoder: &mut E) -> Result<(), EncodeError> {
        // Encode the length first
        (self.inner.len() as u32).encode(encoder)?;

        // Encode elements in the `ArrayVec`
        for elem in &self.inner {
            elem.encode(encoder)?;
        }

        Ok(())
    }
}

impl<Context, T, const N: usize> Decode<Context> for CuArray<T, N>
where
    T: Decode<Context> + Clone,
{
    fn decode<D: Decoder<Context = Context>>(decoder: &mut D) -> Result<Self, DecodeError> {
        // Decode the length first
        let len = u32::decode(decoder)? as usize;
        if len > N {
            return Err(DecodeError::OtherString(format!(
                "Decoded length {len} exceeds maximum capacity {N}"
            )));
        }

        // Decode elements into a new `ArrayVec`
        let mut inner = ArrayVec::new();
        for _ in 0..len {
            inner.push(T::decode(decoder)?);
        }

        Ok(Self { inner })
    }
}

impl<'de, Context, T, const N: usize> BorrowDecode<'de, Context> for CuArray<T, N>
where
    T: BorrowDecode<'de, Context> + Clone,
{
    fn borrow_decode<D: BorrowDecoder<'de, Context = Context>>(
        decoder: &mut D,
    ) -> Result<Self, DecodeError> {
        let len = u32::decode(decoder)? as usize;
        if len > N {
            return Err(DecodeError::OtherString(format!(
                "Decoded length {len} exceeds maximum capacity {N}"
            )));
        }

        let mut inner = ArrayVec::new();
        for _ in 0..len {
            inner.push(T::borrow_decode(decoder)?);
        }

        Ok(Self { inner })
    }
}

/// A Copper-friendly wrapper around ArrayVec with bincode serialization support.
///
/// This provides a fixed-capacity, stack-allocated vector that can be efficiently
/// serialized and deserialized. It is particularly useful for message payloads that
/// need to avoid heap allocations while supporting varying lengths of data up to a maximum.
///
/// Unlike standard Vec, CuArrayVec will never reallocate or use the heap for the elements storage.
#[derive(Debug, Clone, Serialize, Deserialize, Reflect)]
#[reflect(opaque, from_reflect = false, no_field_bounds)]
pub struct CuArrayVec<T: Clone, const N: usize>(pub ArrayVec<T, N>);

impl<T: Clone, const N: usize> Default for CuArrayVec<T, N> {
    fn default() -> Self {
        Self(ArrayVec::new())
    }
}

impl<T: Clone, const N: usize> CuArrayVec<T, N> {
    pub fn len(&self) -> usize {
        self.0.len()
    }

    pub fn is_empty(&self) -> bool {
        self.0.is_empty()
    }
}

impl<T, const N: usize> Encode for CuArrayVec<T, N>
where
    T: Clone + Encode + 'static,
{
    fn encode<E: Encoder>(&self, encoder: &mut E) -> Result<(), EncodeError> {
        let CuArrayVec(inner) = self;
        inner.as_slice().encode(encoder)
    }
}

/// Decodes the slice length written by `Encode` and checks it against `N` before any
/// element is read, so a corrupt length cannot trigger a large allocation.
fn decode_array_vec_len<D: Decoder, const N: usize>(decoder: &mut D) -> Result<usize, DecodeError> {
    let len = u64::decode(decoder)?;
    let len = usize::try_from(len).map_err(|_| DecodeError::OutsideUsizeRange(len))?;
    if len > N {
        return Err(DecodeError::ArrayLengthMismatch {
            required: N,
            found: len,
        });
    }
    Ok(len)
}

impl<Context, T, const N: usize> Decode<Context> for CuArrayVec<T, N>
where
    T: Clone + Decode<Context> + 'static,
{
    fn decode<D: Decoder<Context = Context>>(decoder: &mut D) -> Result<Self, DecodeError> {
        let mut batch = Self::default();
        batch.decode_into(decoder)?;
        Ok(batch)
    }
}

impl<T: Clone + 'static, const N: usize> CuArrayVec<T, N> {
    #[doc(hidden)]
    pub fn decode_into<D: Decoder>(&mut self, decoder: &mut D) -> Result<(), DecodeError>
    where
        T: Decode<D::Context>,
    {
        let len = decode_array_vec_len::<D, N>(decoder)?;
        self.0.clear();
        for _ in 0..len {
            self.0.push(T::decode(decoder)?);
        }
        Ok(())
    }
}

impl<'de, Context, T, const N: usize> BorrowDecode<'de, Context> for CuArrayVec<T, N>
where
    T: Clone + BorrowDecode<'de, Context> + 'static,
{
    fn borrow_decode<D: BorrowDecoder<'de, Context = Context>>(
        decoder: &mut D,
    ) -> Result<Self, DecodeError> {
        let len = decode_array_vec_len::<D, N>(decoder)?;
        let mut array_vec = ArrayVec::new();
        for _ in 0..len {
            array_vec.push(T::borrow_decode(decoder)?);
        }
        Ok(CuArrayVec(array_vec))
    }
}

/// Size a [`CuMembership`] by the number of participant IDs it must cover.
///
/// The argument is a constant `usize` expression. Storage rounds up to whole
/// bytes, so `cu_membership!(9)` can represent IDs 0 through 15.
///
/// ```
/// use cu29_runtime::cu_membership;
///
/// const COUNT: usize = 200;
/// type Fleet = cu_membership!(COUNT);
/// assert_eq!(size_of::<Fleet>(), 25);
/// assert_eq!(Fleet::CAPACITY, 200);
/// ```
#[macro_export]
macro_rules! cu_membership {
    ($capacity:expr $(,)?) => {
        $crate::payload::CuMembership<{ ::core::primitive::usize::div_ceil($capacity, 8) }>
    };
}

/// Snapshot of participants currently visible to this instance.
pub type CuMembership<const BYTES: usize = 32> = CuInstanceSet<BYTES>;

/// A bounded set with one bit per numeric instance ID.
///
/// The const parameter is storage in bytes. The default covers IDs 0 through 255.
/// Use [`cu_membership!`](crate::cu_membership) to specify a participant count instead.
/// A source can send a full snapshot initially and on changes only. Consumers
/// retain the last snapshot in a [`CuLatchedState`] when the message has no
/// payload. A present but empty snapshot means nobody is visible.
///
/// ```
/// use cu29_runtime::payload::CuInstanceSet;
///
/// let mut previous = CuInstanceSet::<32>::default();
/// previous.set(7, true);
/// let mut current = previous;
/// current.set(7, false);
/// current.set(42, true);
/// assert!(current.joined_since(&previous).eq([42]));
/// assert!(current.left_since(&previous).eq([7]));
/// ```
#[derive(Clone, Copy, Debug, PartialEq, Eq, Reflect)]
#[reflect(opaque, from_reflect = false)]
pub struct CuInstanceSet<const BYTES: usize = 32>([u8; BYTES]);

impl<const BYTES: usize> Default for CuInstanceSet<BYTES> {
    fn default() -> Self {
        Self([0; BYTES])
    }
}

impl<const BYTES: usize> CuInstanceSet<BYTES> {
    /// Number of representable IDs, starting at zero.
    pub const CAPACITY: usize = BYTES * 8;

    /// Set presence and return whether a bit changed. Out-of-range IDs are ignored.
    pub fn set(&mut self, id: u32, present: bool) -> bool {
        let Some(byte) = self.0.get_mut((id / 8) as usize) else {
            return false;
        };
        let bit = 1 << (id % 8);
        let old = *byte;
        if present {
            *byte |= bit;
        } else {
            *byte &= !bit;
        }
        old != *byte
    }

    /// Is this participant visible? Out-of-range IDs are absent.
    pub fn contains(&self, id: u32) -> bool {
        self.0
            .get((id / 8) as usize)
            .is_some_and(|byte| byte & (1 << (id % 8)) != 0)
    }

    /// Number of visible participants.
    pub fn count(&self) -> usize {
        self.0.iter().map(|byte| byte.count_ones() as usize).sum()
    }

    /// Visible IDs in ascending order.
    pub fn members(&self) -> impl Iterator<Item = u32> + '_ {
        Self::ids(self.0.iter().copied())
    }

    /// IDs visible now but absent in the previous snapshot, in ascending order.
    pub fn joined_since<'a>(&'a self, previous: &'a Self) -> impl Iterator<Item = u32> + 'a {
        Self::ids(
            self.0
                .iter()
                .zip(&previous.0)
                .map(|(&now, &old)| now & !old),
        )
    }

    /// IDs absent now but visible in the previous snapshot, in ascending order.
    pub fn left_since<'a>(&'a self, previous: &'a Self) -> impl Iterator<Item = u32> + 'a {
        previous.joined_since(self)
    }

    fn ids(bytes: impl Iterator<Item = u8>) -> impl Iterator<Item = u32> {
        bytes.enumerate().flat_map(|(index, mut bits)| {
            core::iter::from_fn(move || {
                if bits == 0 {
                    return None;
                }
                let bit = bits.trailing_zeros();
                bits &= bits - 1;
                Some(index as u32 * 8 + bit)
            })
        })
    }
}

// Serde's array implementations stop at 32 elements. Keep larger rosters bounded too.
impl<const BYTES: usize> serde::Serialize for CuInstanceSet<BYTES> {
    fn serialize<S: serde::Serializer>(&self, serializer: S) -> Result<S::Ok, S::Error> {
        self.0.as_slice().serialize(serializer)
    }
}

impl<'de, const BYTES: usize> serde::Deserialize<'de> for CuInstanceSet<BYTES> {
    fn deserialize<D: serde::Deserializer<'de>>(deserializer: D) -> Result<Self, D::Error> {
        let bytes = ArrayVec::<u8, BYTES>::deserialize(deserializer)?;
        bytes
            .into_inner()
            .map(Self)
            .map_err(|_| serde::de::Error::custom("incorrect instance bitmap length"))
    }
}

// Encode the fixed array directly, without a length prefix.
impl<const BYTES: usize> Encode for CuInstanceSet<BYTES> {
    fn encode<E: Encoder>(&self, encoder: &mut E) -> Result<(), EncodeError> {
        self.0.encode(encoder)
    }
}

impl<Context, const BYTES: usize> Decode<Context> for CuInstanceSet<BYTES> {
    fn decode<D: Decoder<Context = Context>>(decoder: &mut D) -> Result<Self, DecodeError> {
        Decode::decode(decoder).map(Self)
    }
}

impl<'de, Context, const BYTES: usize> BorrowDecode<'de, Context> for CuInstanceSet<BYTES> {
    fn borrow_decode<D: BorrowDecoder<'de, Context = Context>>(
        decoder: &mut D,
    ) -> Result<Self, DecodeError> {
        Self::decode(decoder)
    }
}

impl<const BYTES: usize> bincode::ValueDecode for CuInstanceSet<BYTES> {
    const DECODE: &'static bincode::ValueDecodeSpec = <[u8; BYTES] as bincode::ValueDecode>::DECODE;
}

/// Destination instances within one subsystem.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Encode, Decode, Serialize, Deserialize, Reflect)]
#[reflect(opaque, from_reflect = false, no_field_bounds)]
pub enum CuRecipients<const BYTES: usize> {
    /// One zero-based instance ID.
    One(u32),
    /// Fan out the same value to the set bits, in ascending order.
    Many(CuInstanceSet<BYTES>),
    /// Broadcast once to every instance in the destination subsystem, including self.
    All,
}

impl<const BYTES: usize> From<u32> for CuRecipients<BYTES> {
    fn from(id: u32) -> Self {
        Self::One(id)
    }
}

impl<const BYTES: usize> From<&CuInstanceSet<BYTES>> for CuRecipients<BYTES> {
    fn from(set: &CuInstanceSet<BYTES>) -> Self {
        Self::Many(*set)
    }
}

impl<const BYTES: usize> CuRecipients<BYTES> {
    /// Expand `All` using the destination inventory. Explicit IDs are never truncated,
    /// so transports can reject out-of-range destinations before sending.
    pub fn members(&self, instance_count: u32) -> impl Iterator<Item = u32> + '_ {
        let (one, many, count) = match self {
            Self::One(id) => (Some(*id), None, 0),
            Self::Many(set) => (None, Some(set), 0),
            Self::All => (None, None, instance_count),
        };
        one.into_iter()
            .chain(many.into_iter().flat_map(CuInstanceSet::members))
            .chain(0..count)
    }
}

/// Outgoing message with routing information local to the sending bridge.
#[derive(Clone, Debug, Encode, Decode, Serialize, Deserialize, Reflect)]
#[reflect(opaque, from_reflect = false, no_field_bounds)]
pub struct CuAddressed<T: Clone, const BYTES: usize> {
    /// Inferred when the bus has a single subscriber subsystem.
    pub subsystem: Option<u16>,
    pub to: CuRecipients<BYTES>,
    pub payload: T,
}

/// Ordered publications for an addressed bus. Each entry may target a different set.
pub type CuTxBatch<T, const N: usize, const BYTES: usize = 32> =
    CuArrayVec<CuAddressed<T, BYTES>, N>;

/// Ordered samples received in one graph iteration, with independent metadata.
pub type CuRxBatch<T, const N: usize> = CuArrayVec<crate::cutask::CuMsg<T>, N>;

impl<T: Clone, const N: usize, const BYTES: usize> CuTxBatch<T, N, BYTES> {
    /// Queue one publication on a single-subsystem bus. A full batch is unchanged.
    pub fn send_to(
        &mut self,
        to: impl Into<CuRecipients<BYTES>>,
        payload: T,
    ) -> cu29_traits::CuResult<()> {
        self.push_addressed(None, to.into(), payload)
    }

    /// Select the subscriber subsystem explicitly on a multi-subsystem bus.
    pub fn send_to_subsystem(
        &mut self,
        subsystem: u16,
        to: impl Into<CuRecipients<BYTES>>,
        payload: T,
    ) -> cu29_traits::CuResult<()> {
        self.push_addressed(Some(subsystem), to.into(), payload)
    }

    fn push_addressed(
        &mut self,
        subsystem: Option<u16>,
        to: CuRecipients<BYTES>,
        payload: T,
    ) -> cu29_traits::CuResult<()> {
        self.0
            .try_push(CuAddressed {
                subsystem,
                to,
                payload,
            })
            .map_err(|_| cu29_traits::CuError::from("Addressed transmit batch full"))
    }
}

/// Producer-side update for a stateful value cached by downstream consumers.
///
/// Use this when a value is logically "sticky" across cycles, but you still want its
/// evolution to be explicit in the message stream. A typical producer pattern is:
///
/// - emit [`Self::Set`] when the value first becomes available or changes
/// - emit [`Self::NoChange`] on cycles where the previously latched value remains valid
/// - emit [`Self::Clear`] when the cached value must be invalidated
///
/// Each consumer that cares about the value should keep a local [`CuLatchedState`] and
/// apply incoming updates to it. Copper does not implicitly retain or replay the previous
/// payload for you; the state transition is part of the payload itself.
///
/// `NoChange` is intentionally the first variant so its bincode discriminant is zero.
///
/// # Examples
///
/// ```
/// use cu29_runtime::payload::{CuLatchedState, CuLatchedStateUpdate};
///
/// let mut calibration = CuLatchedState::default();
///
/// calibration.update(&CuLatchedStateUpdate::Set(42u32));
/// assert_eq!(calibration.get(), Some(&42));
///
/// calibration.update(&CuLatchedStateUpdate::NoChange);
/// assert_eq!(calibration.get(), Some(&42));
///
/// calibration.update_owned(CuLatchedStateUpdate::Clear);
/// assert!(calibration.is_unset());
/// ```
#[derive(Clone, Debug, Default, PartialEq, Serialize, Deserialize, Encode, Decode, Reflect)]
#[reflect(opaque, from_reflect = false, no_field_bounds)]
pub enum CuLatchedStateUpdate<T: Clone> {
    /// Leave the consumer-side cache unchanged for this cycle.
    #[default]
    NoChange,
    /// Replace the consumer-side cache with a new value.
    Set(T),
    /// Remove the consumer-side cached value.
    Clear,
}

impl<T: Clone> CuLatchedStateUpdate<T> {
    /// Returns `true` when this update leaves the cached value unchanged.
    pub fn is_no_change(&self) -> bool {
        matches!(self, Self::NoChange)
    }

    /// Returns `true` when this update carries a replacement value.
    pub fn is_set(&self) -> bool {
        matches!(self, Self::Set(_))
    }

    /// Returns `true` when this update clears the cached value.
    pub fn is_clear(&self) -> bool {
        matches!(self, Self::Clear)
    }
}

impl<T: Clone> From<T> for CuLatchedStateUpdate<T> {
    fn from(value: T) -> Self {
        Self::Set(value)
    }
}

/// Consumer-side cache updated by [`CuLatchedStateUpdate`].
///
/// This is typically stored in a task struct and updated as messages arrive. It is not a
/// runtime-managed global store; each consumer keeps its own copy of the latched state so
/// replay and deterministic execution follow the same update sequence as live execution.
#[derive(Clone, Debug, Default, PartialEq, Serialize, Deserialize, Encode, Decode, Reflect)]
#[reflect(opaque, from_reflect = false, no_field_bounds)]
pub enum CuLatchedState<T: Clone> {
    /// No value has been latched yet, or the previous value was cleared.
    #[default]
    Unset,
    /// The most recently latched value.
    Set(T),
}

impl<T: Clone> CuLatchedState<T> {
    /// Creates an empty latched state.
    pub fn new() -> Self {
        Self::Unset
    }

    /// Returns `true` when a value is currently latched.
    pub fn is_set(&self) -> bool {
        matches!(self, Self::Set(_))
    }

    /// Returns `true` when no value is currently latched.
    pub fn is_unset(&self) -> bool {
        matches!(self, Self::Unset)
    }

    /// Returns the currently latched value, if any.
    pub fn get(&self) -> Option<&T> {
        match self {
            Self::Unset => None,
            Self::Set(value) => Some(value),
        }
    }

    /// Returns the currently latched value as a shared reference, if any.
    ///
    /// This is equivalent to [`Self::get`].
    pub fn as_ref(&self) -> Option<&T> {
        self.get()
    }

    /// Replaces the currently latched value.
    pub fn set(&mut self, value: T) {
        *self = Self::Set(value);
    }

    /// Clears the currently latched value.
    pub fn clear(&mut self) {
        *self = Self::Unset;
    }

    /// Removes and returns the currently latched value, leaving the state unset.
    pub fn take(&mut self) -> Option<T> {
        let previous = core::mem::take(self);
        match previous {
            Self::Unset => None,
            Self::Set(value) => Some(value),
        }
    }

    /// Applies an owned update without cloning the payload value.
    pub fn update_owned(&mut self, update: CuLatchedStateUpdate<T>) {
        match update {
            CuLatchedStateUpdate::NoChange => {}
            CuLatchedStateUpdate::Set(value) => self.set(value),
            CuLatchedStateUpdate::Clear => self.clear(),
        }
    }
}

impl<T: Clone> CuLatchedState<T> {
    /// Applies a borrowed update, cloning only when the update contains a new value.
    pub fn update(&mut self, update: &CuLatchedStateUpdate<T>) {
        match update {
            CuLatchedStateUpdate::NoChange => {}
            CuLatchedStateUpdate::Set(value) => self.set(value.clone()),
            CuLatchedStateUpdate::Clear => self.clear(),
        }
    }
}

impl<T: Clone + bincode::ValueDecode, const N: usize> bincode::ValueDecode for CuArray<T, N> {
    const DECODE: &'static bincode::ValueDecodeSpec = &bincode::ValueDecodeSpec::Sequence {
        element: bincode::value_decode::ValueDecodeRef::of::<T>(),
        count: bincode::value_decode::Scalar::U32,
        capacity: Some(N),
    };
}

impl<T: Clone + bincode::ValueDecode, const N: usize> bincode::ValueDecode for CuArrayVec<T, N> {
    const DECODE: &'static bincode::ValueDecodeSpec = &bincode::ValueDecodeSpec::Sequence {
        element: bincode::value_decode::ValueDecodeRef::of::<T>(),
        count: bincode::value_decode::Scalar::U64,
        capacity: Some(N),
    };
}
