//! The survey builds a single immutable track in the start frame.
//! The handoff carries the corrected pose so racing starts on the next sensor sample.
use crate::track::Section;
use std::sync::Arc;

macro_rules! freeze_state {
    ($task:ty $(, $migration:item)?) => {
        impl cu29::prelude::Freezable for $task {
            $($migration)?
            fn freeze<E: bincode::enc::Encoder>(
                &self,
                e: &mut E,
            ) -> Result<(), bincode::error::EncodeError> {
                bincode::Encode::encode(&bincode::serde::Compat(self), e)
            }
            fn thaw<D: bincode::de::Decoder>(
                &mut self,
                d: &mut D,
            ) -> Result<(), bincode::error::DecodeError> {
                *self = <bincode::serde::Compat<Self> as bincode::Decode<_>>::decode(d)?.0;
                Ok(())
            }
        }
    };
}

pub mod actuation;
pub mod control;
pub mod corridor;
pub mod localization;
pub mod measurements;
#[cfg(feature = "pursuit")]
pub mod racing_line;
pub(crate) mod skidpad;
pub mod survey;
pub mod track_builder;
pub use actuation::ERPM_PER_MPS;
#[cfg(feature = "twin")]
pub(crate) use track_builder::STATION_SPACING;
type Road = Arc<Vec<Section>>;
