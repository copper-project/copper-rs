use cu29::bincode::{Decode, Encode};
use cu29::prelude::*;
use serde::{Deserialize, Serialize};
use std::hint::black_box;

#[derive(Default, Debug, Clone, Encode, Decode, Serialize, Deserialize, Reflect)]
pub struct BenchPayload {
    pub marker: u64,
    pub bytes: Vec<u8>,
    pub samples: Vec<f32>,
    #[cfg(all(feature = "uring", target_os = "linux"))]
    pub frozen: Option<CuFrozenBytes>,
}

#[derive(Reflect)]
pub struct BenchSource {
    payload_bytes: usize,
    f32_elements: usize,
    next_marker: u64,
    #[cfg(all(feature = "uring", target_os = "linux"))]
    #[reflect(ignore)]
    frozen: Option<CuFrozenBytes>,
}

impl Freezable for BenchSource {
    fn freeze<E: bincode::enc::Encoder>(
        &self,
        encoder: &mut E,
    ) -> Result<(), bincode::error::EncodeError> {
        Encode::encode(&self.next_marker, encoder)
    }

    fn thaw<D: bincode::de::Decoder>(
        &mut self,
        decoder: &mut D,
    ) -> Result<(), bincode::error::DecodeError> {
        self.next_marker = Decode::decode(decoder)?;
        Ok(())
    }
}

impl CuSrcTask for BenchSource {
    type Resources<'r> = ();
    type Output<'m> = output_msg!(BenchPayload);

    fn new(config: Option<&ComponentConfig>, _resources: Self::Resources<'_>) -> CuResult<Self>
    where
        Self: Sized,
    {
        let payload_bytes = config
            .and_then(|cfg| cfg.get::<u64>("payload_bytes").ok().flatten())
            .unwrap_or(256 * 1024) as usize;
        Ok(Self {
            payload_bytes,
            f32_elements: config
                .map(|cfg| cfg.get::<u64>("f32_elements"))
                .transpose()?
                .flatten()
                .unwrap_or(0) as usize,
            next_marker: 0,
            #[cfg(all(feature = "uring", target_os = "linux"))]
            frozen: if let Some(n) = config
                .map(|cfg| cfg.get::<u64>("frozen_bytes"))
                .transpose()?
                .flatten()
            {
                Some(
                    CuHandle::new_detached(vec![0x5a; n as usize])
                        .try_freeze_bytes()
                        .map_err(|_| CuError::from("Cannot freeze benchmark frame"))?,
                )
            } else {
                None
            },
        })
    }

    fn process(&mut self, ctx: &CuContext, output: &mut Self::Output<'_>) -> CuResult<()> {
        output.tov = Some(ctx.now()).into();
        let payload = output
            .payload_mut()
            .get_or_insert_with(BenchPayload::default);
        payload.marker = self.next_marker;
        #[cfg(all(feature = "uring", target_os = "linux"))]
        if let Some(frame) = &self.frozen {
            payload.frozen = Some(frame.clone());
            self.next_marker = self.next_marker.wrapping_add(1);
            return Ok(());
        }
        if self.f32_elements > 0 {
            fill_payload(&mut payload.samples, self.f32_elements, self.next_marker);
        } else {
            fill_payload(&mut payload.bytes, self.payload_bytes, self.next_marker);
        }
        self.next_marker = self.next_marker.wrapping_add(1);
        Ok(())
    }
}

fn fill_payload<T: From<u8> + Copy>(values: &mut Vec<T>, len: usize, marker: u64) {
    values.resize(len, T::from(0));
    if let Some(first) = values.first_mut() {
        *first = T::from(marker as u8);
    }
    if let Some(last) = values.last_mut() {
        *last = T::from((marker >> 8) as u8);
    }
}

#[derive(Reflect, Default)]
pub struct BenchSink {
    last_seen: u64,
}

impl Freezable for BenchSink {
    fn freeze<E: bincode::enc::Encoder>(
        &self,
        encoder: &mut E,
    ) -> Result<(), bincode::error::EncodeError> {
        Encode::encode(&self.last_seen, encoder)
    }

    fn thaw<D: bincode::de::Decoder>(
        &mut self,
        decoder: &mut D,
    ) -> Result<(), bincode::error::DecodeError> {
        self.last_seen = Decode::decode(decoder)?;
        Ok(())
    }
}

impl CuSinkTask for BenchSink {
    type Resources<'r> = ();
    type Input<'m> = input_msg!(BenchPayload);

    fn new(_config: Option<&ComponentConfig>, _resources: Self::Resources<'_>) -> CuResult<Self>
    where
        Self: Sized,
    {
        Ok(Self::default())
    }

    fn process(&mut self, _ctx: &CuContext, input: &Self::Input<'_>) -> CuResult<()> {
        if let Some(payload) = input.payload() {
            self.last_seen = payload.marker;
            black_box(self.last_seen);
            black_box((payload.bytes.first(), payload.samples.first()));
        }
        Ok(())
    }
}

/// Restore the two task frames and replay the source marker observed by the sink.
pub fn replay_keyframe(
    frame: &cu29::curuntime::KeyFrame,
    config: &ComponentConfig,
) -> CuResult<u64> {
    use cu29::curuntime::{KeyFramePayloadReader, thaw_keyframe_component};
    let mut source = BenchSource::new(Some(config), ())?;
    let mut sink = BenchSink::default();
    let mut frames = KeyFramePayloadReader::new(frame)?;
    thaw_keyframe_component(&mut source, frames.next_frame()?)?;
    thaw_keyframe_component(&mut sink, frames.next_frame()?)?;
    frames.finish()?;

    let ctx = CuContext::builder(RobotClock::new())
        .cl_id(frame.culistid)
        .build();
    let mut msg = CuMsg::default();
    source.process(&ctx, &mut msg)?;
    let marker = msg
        .payload()
        .expect("benchmark source emits a payload")
        .marker;
    if sink.last_seen != marker.saturating_sub(1) {
        return Err(CuError::from(
            "Restored sink state disagrees with the replayed source marker",
        ));
    }
    sink.process(&ctx, &msg)?;
    Ok(sink.last_seen)
}
