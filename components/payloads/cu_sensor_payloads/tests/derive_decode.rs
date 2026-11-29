use bincode::de::Decoder;
use bincode::error::DecodeError;
use bincode::{Decode, Encode};
use cu_sensor_payloads::{
    CuDepthLength, CuDepthMap, CuDepthMapFormat, CuImage, CuImageBufferFormat,
};
use cu29::pool::CuSharedMemoryBuffer;
use cu29::prelude::*;
use cu29::units::si::f32::Length;
use cu29::units::si::length::meter;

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
