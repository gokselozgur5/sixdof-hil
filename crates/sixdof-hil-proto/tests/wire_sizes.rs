use sixdof_hil_proto::cobs::{encode, encoded_len, max_encoded_len};

const BLOCK_LENGTHS: &[usize] = &[0, 1, 253, 254, 255, 507, 508, 509];

fn encode_len(payload: &[u8]) -> usize {
    let mut out = vec![0; max_encoded_len(payload.len()).unwrap()];
    encode(payload, &mut out).unwrap()
}

#[test]
fn published_bounds_cover_zero_and_nonzero_payloads_at_block_boundaries() {
    for &len in BLOCK_LENGTHS {
        let zeros = vec![0; len];
        let nonzero = vec![0xA5; len];
        let bound = max_encoded_len(len).unwrap();
        let zero_len = encoded_len(&zeros).unwrap();
        let nonzero_len = encoded_len(&nonzero).unwrap();
        assert!(zero_len <= bound, "zero payload length {len}");
        assert!(nonzero_len <= bound, "nonzero payload length {len}");
        assert_eq!(nonzero_len, bound, "nonzero payload length {len}");
        assert_eq!(encode_len(&zeros), zero_len);
        assert_eq!(encode_len(&nonzero), nonzero_len);
    }
}
