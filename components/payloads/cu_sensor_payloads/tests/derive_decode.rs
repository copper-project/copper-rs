use bincode::de::Decoder;
use bincode::enc::Encoder;
use bincode::error::{DecodeError, EncodeError};
use bincode::{Decode, Encode};
use cu_sensor_payloads::{
    CuDepthLength, CuDepthMap, CuDepthMapFormat, CuImage, CuImageBufferFormat,
};
use cu29::pool::CuSharedMemoryBuffer;
use cu29::prelude::*;
use cu29::units::si::f32::Length;
use cu29::units::si::length::meter;
use cu29_value::decode::{ValueDecodeDescription, ValueDecodeLimits};

// The derive also implements `BorrowDecode`, so every field needs `BorrowDecode<'_, ()>`.
#[derive(Debug, Encode, Decode)]
#[bincode(decode_context = "()")]
struct HandlePayload {
    image: CuImage<Vec<u8>>,
    depth: CuDepthMap<Vec<Length>, CuDepthLength>,
    raw: CuHandle<Vec<u8>>,
    shared: CuHandle<CuSharedMemoryBuffer<u8>>,
}

#[test]
fn test_payload_holding_handles_derives_decode() {
    let payload = HandlePayload {
        image: CuImage::new(
            CuImageBufferFormat {
                width: 1,
                height: 1,
                stride: 3,
                pixel_format: *b"RGB3",
            },
            CuHandle::new_detached(vec![1, 2, 3]),
        ),
        depth: CuDepthMap::new(
            CuDepthMapFormat {
                width: 2,
                height: 1,
                stride: 2,
            },
            CuHandle::new_detached(vec![Length::new::<meter>(1.5), Length::new::<meter>(2.0)]),
        ),
        raw: CuHandle::new_detached(vec![4, 5]),
        shared: CuHandle::new_detached(
            CuSharedMemoryBuffer::from_vec_detached(vec![6, 7]).unwrap(),
        ),
    };

    let config = bincode::config::standard();
    let encoded = bincode::encode_to_vec(&payload, config).unwrap();

    let (decoded, _): (HandlePayload, _) = bincode::decode_from_slice(&encoded, config).unwrap();
    let (borrowed, _): (HandlePayload, _) =
        bincode::borrow_decode_from_slice(&encoded, config).unwrap();
    for payload in [decoded, borrowed] {
        let pixels = payload.image.with_plane_bytes(0, |bytes, _| bytes.to_vec());
        assert_eq!(pixels.unwrap(), [1, 2, 3]);
        assert_eq!(payload.depth.get_meters(1, 0), Some(2.0));
        assert_eq!(payload.raw.with_inner(|inner| inner.to_vec()), [4, 5]);
        assert_eq!(payload.shared.with_inner(|inner| inner.to_vec()), [6, 7]);
    }
}

// A downstream crate owns its context type, so it can give a handle its own decoding.
// This must keep compiling: a generic `Decode<Context>` impl on the handle would overlap with it.
struct MyContext {
    frames: Vec<Vec<u8>>,
}

impl Decode<MyContext> for CuHandle<Vec<u8>> {
    fn decode<D: Decoder<Context = MyContext>>(decoder: &mut D) -> Result<Self, DecodeError> {
        let frame: u32 = Decode::decode(decoder)?;
        let bytes = decoder.context().frames.get(frame as usize).cloned();
        bytes
            .map(CuHandle::new_detached)
            .ok_or(DecodeError::Other("unknown frame"))
    }
}

#[test]
fn test_downstream_context_can_decode_a_handle_its_own_way() {
    let config = bincode::config::standard();
    let encoded = bincode::encode_to_vec(1u32, config).unwrap();
    let context = MyContext {
        frames: vec![vec![1], vec![2, 3]],
    };

    let (handle, _): (CuHandle<Vec<u8>>, _) =
        bincode::decode_from_slice_with_context(&encoded, config, context).unwrap();
    assert_eq!(handle.with_inner(|inner| inner.to_vec()), [2, 3]);
}

// Caller-supplied index that resolves recorded frame ids to their pixels.
struct RecordingIndex {
    frames: Vec<Vec<u8>>,
}

// A frame logged as its id in the recording.
struct RecordedFrame {
    id: u32,
    pixels: Vec<u8>,
}

impl Encode for RecordedFrame {
    fn encode<E: Encoder>(&self, encoder: &mut E) -> Result<(), EncodeError> {
        Encode::encode(&self.id, encoder)
    }
}

impl Decode<RecordingIndex> for RecordedFrame {
    fn decode<D: Decoder<Context = RecordingIndex>>(decoder: &mut D) -> Result<Self, DecodeError> {
        let id: u32 = Decode::decode(decoder)?;
        let pixels = decoder.context().frames.get(id as usize).cloned();
        let pixels = pixels.ok_or(DecodeError::Other("unknown frame"))?;
        Ok(Self { id, pixels })
    }
}

bincode::impl_borrow_decode_with_context!(RecordedFrame, RecordingIndex);

// The frame decodes through the caller's index, the wrapped handle through Copper's decoding.
#[derive(Encode, Decode)]
#[bincode(decode_context = "RecordingIndex")]
struct ReplayedFrame {
    frame: RecordedFrame,
    mask: CuStdDecode<CuHandle<Vec<u8>>>,
}

#[test]
fn test_std_decode_field_next_to_a_context_field() {
    let payload = ReplayedFrame {
        frame: RecordedFrame {
            id: 1,
            pixels: Vec::new(),
        },
        mask: CuStdDecode(CuHandle::new_detached(vec![4, 5])),
    };
    let config = bincode::config::standard();
    let encoded = bincode::encode_to_vec(&payload, config).unwrap();
    let index = || RecordingIndex {
        frames: vec![vec![1], vec![2, 3]],
    };

    let (decoded, _): (ReplayedFrame, _) =
        bincode::decode_from_slice_with_context(&encoded, config, index()).unwrap();
    let (borrowed, _): (ReplayedFrame, _) =
        bincode::borrow_decode_from_slice_with_context(&encoded, config, index()).unwrap();
    for payload in [decoded, borrowed] {
        assert_eq!(payload.frame.id, 1);
        assert_eq!(payload.frame.pixels, [2, 3]);
        assert_eq!(payload.mask.with_inner(|inner| inner.to_vec()), [4, 5]);
    }
}

fn assert_payload<T: CuMsgPayload>() {}

#[test]
fn test_std_decode_is_transparent_on_the_wire() {
    assert_payload::<CuStdDecode<CuImage<Vec<u8>>>>();

    let image = CuImage::new(
        CuImageBufferFormat {
            width: 1,
            height: 1,
            stride: 3,
            pixel_format: *b"RGB3",
        },
        CuHandle::new_detached(vec![1, 2, 3]),
    );
    let config = bincode::config::standard();
    let bytes = bincode::encode_to_vec(&image, config).unwrap();
    assert_eq!(
        bincode::encode_to_vec(CuStdDecode(image), config).unwrap(),
        bytes
    );

    // Offline log readers see the same value with or without the wrapper.
    let read = |description: ValueDecodeDescription| {
        description
            .decode(&bytes, config, ValueDecodeLimits::default())
            .unwrap()
    };
    assert_eq!(
        read(ValueDecodeDescription::from_type::<CuStdDecode<CuImage<Vec<u8>>>>().unwrap()),
        read(ValueDecodeDescription::from_type::<CuImage<Vec<u8>>>().unwrap())
    );
}
