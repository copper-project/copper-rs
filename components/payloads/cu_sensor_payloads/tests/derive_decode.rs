use bincode::{Decode, Encode};
use cu_sensor_payloads::{
    CuDepthLength, CuDepthMap, CuDepthMapFormat, CuImage, CuImageBufferFormat,
};
use cu29::pool::CuSharedMemoryBuffer;
use cu29::prelude::*;
use cu29::units::si::f32::Length;
use cu29::units::si::length::meter;

// `#[derive(Decode)]` requires every field to decode under any context.
#[derive(Debug, Encode, Decode)]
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
