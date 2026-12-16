#[cfg(test)]
mod tests {
    use bincode::{Decode, Encode, config};
    use cu29_runtime::payload::{
        CuArray, CuArrayVec, CuLatchedState, CuLatchedStateUpdate, CuMembership, CuRecipients,
    };

    #[test]
    fn all_recipients_follow_inventory_instead_of_bitmap_capacity() {
        let all = CuRecipients::<1>::All;
        assert!(all.members(0).next().is_none());
        assert!(all.members(12).eq(0..12));
        let bytes = bincode::encode_to_vec(all, config::standard()).unwrap();
        let (decoded, _) =
            bincode::decode_from_slice::<CuRecipients<1>, _>(&bytes, config::standard()).unwrap();
        assert_eq!(decoded, all);
        let mut set = CuMembership::<1>::default();
        set.set(7, true);
        assert!(CuRecipients::Many(set).members(3).eq([7]));
        assert!(CuRecipients::<1>::One(9).members(3).eq([9]));
    }

    #[test]
    fn membership_macro_rounds_up_to_whole_bytes() {
        use cu29_runtime::cu_membership;

        const COUNT: usize = 200;
        type Fleet = cu_membership!(COUNT);
        type Larger = cu_membership!(COUNT + 1,);
        assert_eq!(size_of::<cu_membership!(0)>(), 0);
        assert_eq!(size_of::<cu_membership!(1)>(), 1);
        assert_eq!(size_of::<Fleet>(), 25);
        assert_eq!(size_of::<Larger>(), 26);
        let mut view: CuMembership<26> = Larger::default();
        assert!(view.set(200, true));
        assert_eq!(Larger::CAPACITY, 208);
    }

    #[test]
    fn membership_diffs_are_ordered_and_bounded() {
        let mut first = CuMembership::<32>::default();
        assert_eq!(core::mem::size_of_val(&first), 32);
        assert_eq!(first.count(), 0);
        for id in [255, 0, 7, 8, 63, 64] {
            assert!(first.set(id, true));
            assert!(!first.set(id, true));
        }
        assert!(!first.set(256, true));
        assert!(!first.contains(u32::MAX));
        assert_eq!(first.count(), 6);
        assert!(first.members().eq([0, 7, 8, 63, 64, 255]));
        let mut next = first;
        assert!(next.set(0, false));
        assert!(next.set(64, false));
        assert!(next.set(42, true));
        assert!(next.set(2, true));
        assert!(next.joined_since(&first).eq([2, 42]));
        assert!(next.left_since(&first).eq([0, 64]));
        assert!(first.left_since(&first).next().is_none());
        assert!(CuMembership::<0>::default().members().next().is_none());
    }

    #[test]
    fn membership_round_trips_independently_of_transport() {
        type Fleet = CuMembership<128>;
        let mut fleet = Fleet::default();
        fleet.set(1023, true);
        let bytes = bincode::encode_to_vec(fleet, config::standard()).unwrap();
        assert_eq!(bytes.len(), 128);
        let (decoded, _): (Fleet, _) =
            bincode::decode_from_slice(&bytes, config::standard()).unwrap();
        assert_eq!(decoded, fleet);
        let json = serde_json::to_string(&fleet).unwrap();
        assert_eq!(serde_json::from_str::<Fleet>(&json).unwrap(), fleet);
        assert!(serde_json::from_str::<Fleet>("[1]").is_err());
        assert!(serde_json::from_str::<CuMembership<1>>("[0,1]").is_err());
    }

    // Test default initialization
    #[test]
    fn test_cuarrayvec_default() {
        let vec: CuArrayVec<u32, 10> = CuArrayVec::default();
        assert_eq!(vec.0.len(), 0);
        assert_eq!(vec.0.capacity(), 10);
    }

    // Test encoding/decoding with basic types
    #[test]
    fn test_cuarrayvec_encode_decode_basic() {
        let mut vec: CuArrayVec<u32, 5> = CuArrayVec::default();

        vec.0.extend([1, 2, 3]);

        // Encode
        let config = config::standard();
        let encoded = bincode::encode_to_vec(&vec, config).unwrap();

        // Decode
        let (decoded, _): (CuArrayVec<u32, 5>, _) =
            bincode::decode_from_slice(&encoded, config).unwrap();

        // Verify
        assert_eq!(decoded.0.len(), 3);
        assert_eq!(decoded.0[0], 1);
        assert_eq!(decoded.0[1], 2);
        assert_eq!(decoded.0[2], 3);
    }

    // Test decoding with complex types
    #[derive(Debug, Clone, PartialEq, Encode, Decode)]
    struct TestStruct {
        id: u32,
        name: String,
    }

    #[test]
    fn test_cuarrayvec_complex_type() {
        let mut vec: CuArrayVec<TestStruct, 3> = CuArrayVec::default();

        // Add some structs
        vec.0.push(TestStruct {
            id: 1,
            name: "Item 1".to_string(),
        });
        vec.0.push(TestStruct {
            id: 2,
            name: "Item 2".to_string(),
        });

        // Encode
        let config = config::standard();
        let encoded = bincode::encode_to_vec(&vec, config).unwrap();

        // Decode
        let (decoded, _): (CuArrayVec<TestStruct, 3>, _) =
            bincode::decode_from_slice(&encoded, config).unwrap();

        // Verify
        assert_eq!(decoded.0.len(), 2);
        assert_eq!(
            decoded.0[0],
            TestStruct {
                id: 1,
                name: "Item 1".to_string()
            }
        );
        assert_eq!(
            decoded.0[1],
            TestStruct {
                id: 2,
                name: "Item 2".to_string()
            }
        );
    }

    // Test error case: exceeding capacity during decode
    #[test]
    fn test_cuarrayvec_capacity_error() {
        // Create a larger vector than we'll try to decode into
        let mut large_vec: CuArrayVec<u32, 10> = CuArrayVec::default();
        large_vec.0.extend(0..8);

        // Encode the large vector
        let config = config::standard();
        let encoded = bincode::encode_to_vec(&large_vec, config).unwrap();

        // Try to decode into a smaller capacity vector - should fail
        let result: Result<(CuArrayVec<u32, 5>, _), _> =
            bincode::decode_from_slice(&encoded, config);
        assert!(matches!(
            result,
            Err(bincode::error::DecodeError::ArrayLengthMismatch { .. })
        ));
    }

    // A corrupt length prefix must be rejected before anything is allocated for it.
    #[test]
    fn test_cuarrayvec_rejects_oversized_length_prefix() {
        let config = config::standard();
        let encoded = bincode::encode_to_vec(1u64 << 62, config).unwrap();

        let result: Result<(CuArrayVec<u32, 4>, _), _> =
            bincode::decode_from_slice(&encoded, config);
        assert!(matches!(
            result,
            Err(bincode::error::DecodeError::ArrayLengthMismatch {
                required: 4,
                found: 0x4000_0000_0000_0000
            })
        ));

        let result: Result<(CuArrayVec<u32, 4>, _), _> =
            bincode::borrow_decode_from_slice(&encoded, config);
        assert!(matches!(
            result,
            Err(bincode::error::DecodeError::ArrayLengthMismatch {
                required: 4,
                found: 0x4000_0000_0000_0000
            })
        ));
    }

    // Test the borrow decoding functionality with borrowed data
    #[test]
    fn test_cuarrayvec_borrow_decode() {
        let mut vec: CuArrayVec<String, 5> = CuArrayVec::default();

        vec.0.extend(["hello".to_string(), "world".to_string()]);

        // Encode
        let config = config::standard();
        let encoded = bincode::encode_to_vec(&vec, config).unwrap();

        // Use borrowed decoding
        let (decoded, _) =
            bincode::borrow_decode_from_slice::<CuArrayVec<String, 5>, _>(&encoded, config)
                .unwrap();

        // Verify
        assert_eq!(decoded.0.len(), 2);
        assert_eq!(decoded.0[0], "hello");
        assert_eq!(decoded.0[1], "world");
    }

    // `#[derive(Decode)]` requires every field to decode under any context.
    #[derive(Debug, Default, Encode, Decode)]
    struct ArrayPayload {
        array: CuArray<u32, 4>,
        array_vec: CuArrayVec<u32, 4>,
    }

    #[test]
    fn test_payload_holding_arrays_derives_decode() {
        let mut payload = ArrayPayload::default();
        assert!(payload.array_vec.is_empty());
        payload.array.fill_from_iter([1, 2]);
        payload.array_vec.0.extend([3, 4, 5]);
        assert_eq!(payload.array_vec.len(), 3);

        let config = config::standard();
        let encoded = bincode::encode_to_vec(&payload, config).unwrap();

        let (decoded, _): (ArrayPayload, _) = bincode::decode_from_slice(&encoded, config).unwrap();
        assert_eq!(decoded.array.as_slice(), &[1, 2]);
        assert_eq!(decoded.array_vec.0.as_slice(), &[3, 4, 5]);

        let (borrowed, _): (ArrayPayload, _) =
            bincode::borrow_decode_from_slice(&encoded, config).unwrap();
        assert_eq!(borrowed.array.as_slice(), &[1, 2]);
        assert_eq!(borrowed.array_vec.0.as_slice(), &[3, 4, 5]);
    }

    #[test]
    fn test_culatched_state_update_lifecycle() {
        let mut state = CuLatchedState::<u32>::default();
        assert!(state.is_unset());

        let no_change = CuLatchedStateUpdate::NoChange;
        state.update(&no_change);
        assert!(state.is_unset());

        let set = CuLatchedStateUpdate::Set(42);
        state.update(&set);
        assert_eq!(state.get(), Some(&42));

        state.update_owned(CuLatchedStateUpdate::Clear);
        assert!(state.is_unset());
    }

    #[test]
    fn test_culatched_state_round_trip() {
        let config = config::standard();
        let encoded = bincode::encode_to_vec(CuLatchedStateUpdate::Set(7u32), config).unwrap();
        let (decoded, _): (CuLatchedStateUpdate<u32>, _) =
            bincode::decode_from_slice(&encoded, config).unwrap();
        assert_eq!(decoded, CuLatchedStateUpdate::Set(7));
    }

    #[test]
    fn test_culatched_no_change_encodes_to_zero_discriminant() {
        let config = config::standard();
        let encoded =
            bincode::encode_to_vec(CuLatchedStateUpdate::<u32>::NoChange, config).unwrap();
        assert_eq!(encoded, vec![0]);
    }
}
