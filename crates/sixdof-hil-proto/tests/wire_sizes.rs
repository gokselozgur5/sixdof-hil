use sixdof_hil_proto::{
    cobs::{self, encode, encoded_len, max_encoded_len},
    header::{FrameKind, Header, HEADER_LEN},
    wire::HilWireFrame,
};

const BLOCK_LENGTHS: &[usize] = &[0, 1, 253, 254, 255, 507, 508, 509];
const CRC_LEN: usize = 4;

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

    for &payload_len in BLOCK_LENGTHS {
        let bound = HilWireFrame::max_encoded_len(payload_len).unwrap();
        for fill in [0_u8, 0xA5] {
            let payload = vec![fill; payload_len];
            let frame = HilWireFrame {
                header: Header {
                    kind: FrameKind::Command,
                    tick: 1,
                },
                payload: &payload,
            };
            let mut scratch = vec![0; HEADER_LEN + payload_len + CRC_LEN];
            let mut out = vec![0; bound];
            let written = frame.encode_cobs_crc32c(&mut scratch, &mut out).unwrap();
            assert!(written <= bound, "wire payload length {payload_len}");
            assert_eq!(written, cobs::encoded_len(&scratch).unwrap());
        }
    }
}

#[test]
fn overflow_and_exact_fit_buffers_keep_guard_bytes() {
    assert_eq!(
        max_encoded_len(usize::MAX),
        Err(cobs::CobsError::LengthOverflow)
    );
    assert_eq!(
        max_encoded_len(usize::MAX - 2),
        Err(cobs::CobsError::LengthOverflow)
    );
    assert_eq!(
        HilWireFrame::max_encoded_len(usize::MAX),
        Err(sixdof_dynamics::SimError::BufferTooSmall)
    );

    let payload = [0xA5; 255];
    let bound = max_encoded_len(payload.len()).unwrap();
    let mut out = vec![0x5A; bound + 2];
    assert_eq!(encode(&payload, &mut out[..bound]), Ok(bound));
    assert_eq!(&out[bound..], &[0x5A, 0x5A]);

    let zeros = [0; 255];
    let mut guarded = vec![0x5A; bound + 2];
    let written = encode(&zeros, &mut guarded[..bound]).unwrap();
    assert!(written < bound);
    assert!(guarded[written..].iter().all(|&byte| byte == 0x5A));

    let frame = HilWireFrame {
        header: Header {
            kind: FrameKind::Acknowledgment,
            tick: u64::MAX,
        },
        payload: &payload,
    };
    let frame_bound = HilWireFrame::max_encoded_len(payload.len()).unwrap();
    let mut scratch = vec![0; HEADER_LEN + payload.len() + CRC_LEN];
    let mut wire = vec![0x5A; frame_bound + 2];
    let written = frame
        .encode_cobs_crc32c(&mut scratch, &mut wire[..frame_bound])
        .unwrap();
    assert!(written <= frame_bound);
    assert_eq!(&wire[frame_bound..], &[0x5A, 0x5A]);
}
