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
pub(crate) use freeze_state;
