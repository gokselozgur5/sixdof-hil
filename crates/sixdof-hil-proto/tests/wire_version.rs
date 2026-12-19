use sixdof_dynamics::SimError;
use sixdof_hil_proto::{
    header::{FrameKind, Header},
    wire::{HilWireFrame, WireError},
};

const TICK: u64 = 0x0102_0304_0506_0708;
const COMMAND: [u8; 19] = [
    0x0c, 1, 1, 8, 7, 6, 5, 4, 3, 2, 1, 0xaa, 6, 0xbb, 0x7a, 0x06, 0x38, 0x3b, 0,
];

#[test]
fn command_matches_literal_header_and_wire_frame() {
    let frame = HilWireFrame {
        header: Header {
            kind: FrameKind::Command,
            tick: TICK,
        },
        payload: &[0xaa, 0, 0xbb],
    };
    assert_eq!(frame.header.to_bytes(), [1, 1, 8, 7, 6, 5, 4, 3, 2, 1]);
    let mut scratch = [0; 17];
    let mut out = [0; COMMAND.len()];
    assert_eq!(
        frame.encode_cobs_crc32c(&mut scratch, &mut out),
        Ok(COMMAND.len())
    );
    assert_eq!(out, COMMAND);
    assert_eq!(
        HilWireFrame::decode_cobs_crc32c(&COMMAND, TICK, &mut scratch),
        Ok(frame)
    );
}

#[test]
fn unsupported_version_precedes_kind_and_tick_validation() {
    // The checksum covers version 2 and the undefined kind 255.
    let frame = [
        0x0c, 2, 0xff, 8, 7, 6, 5, 4, 3, 2, 1, 0xaa, 6, 0xbb, 0xe5, 0xa9, 0x9b, 0xc5, 0,
    ];
    assert_eq!(
        HilWireFrame::decode_cobs_crc32c(&frame, TICK + 1, &mut [0; 17]),
        Err(WireError::UnsupportedVersion(2))
    );
}

#[test]
fn empty_ack_at_maximum_tick_preserves_short_output() {
    let expected = [
        0x0f, 1, 2, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xe2, 0xa8, 0x55, 0x01, 0,
    ];
    let frame = HilWireFrame {
        header: Header {
            kind: FrameKind::Acknowledgment,
            tick: u64::MAX,
        },
        payload: &[],
    };
    let mut scratch = [0; 14];
    let mut out = [0x55; 17];
    assert_eq!(
        frame.encode_cobs_crc32c(&mut scratch, &mut out[..15]),
        Err(SimError::BufferTooSmall)
    );
    assert_eq!(out, [0x55; 17]);
    assert_eq!(frame.encode_cobs_crc32c(&mut scratch, &mut out), Ok(16));
    assert_eq!(out[..16], expected);
    assert_eq!(out[16], 0x55);
    assert_eq!(
        HilWireFrame::decode_cobs_crc32c(&expected, u64::MAX, &mut scratch),
        Ok(frame)
    );
}

#[test]
fn strict_decoder_maps_malformed_checksum_short_and_ordering_errors() {
    let mut corrupted = COMMAND;
    corrupted[11] ^= 1;
    let mut interior_zero = COMMAND;
    interior_zero[11] = 0;
    let cases: &[(&[u8], u64, SimError)] = &[
        (&COMMAND[..18], TICK, SimError::MalformedCobsFrame),
        (&interior_zero, TICK, SimError::MalformedCobsFrame),
        (&[3, 1, 0], TICK, SimError::MalformedCobsFrame),
        (&corrupted, TICK + 1, SimError::Crc32cMismatch),
        (&[2, 1, 0], TICK, SimError::BufferTooSmall),
        (&COMMAND, TICK - 1, SimError::OutOfOrderTick),
        (&COMMAND, TICK + 1, SimError::OutOfOrderTick),
    ];
    for &(frame, tick, error) in cases {
        assert_eq!(
            HilWireFrame::decode_cobs_crc32c(frame, tick, &mut [0; 17]),
            Err(WireError::Simulation(error))
        );
    }
    assert_eq!(
        HilWireFrame::decode_cobs_crc32c(&COMMAND, TICK, &mut [0; 16]),
        Err(WireError::Simulation(SimError::BufferTooSmall))
    );
}

#[test]
fn unknown_kind_is_reported_after_checksum_validation() {
    use sixdof_hil_proto::{cobs, records};

    let body = [1, 0xff, 8, 7, 6, 5, 4, 3, 2, 1];
    let mut record = [0; 14];
    let mut encoded = [0; 16];
    records::encode(&body, &mut record).unwrap();
    let length = cobs::encode(&record, &mut encoded).unwrap();
    assert_eq!(
        HilWireFrame::decode_cobs_crc32c(&encoded[..length], TICK, &mut record),
        Err(WireError::UnknownKind(0xff))
    );

    // Rebuild the protected record before corrupting the kind byte.
    records::encode(&body, &mut record).unwrap();
    record[1] = 1;
    let length = cobs::encode(&record, &mut encoded).unwrap();
    assert_eq!(
        HilWireFrame::decode_cobs_crc32c(&encoded[..length], TICK, &mut record),
        Err(WireError::Simulation(SimError::Crc32cMismatch))
    );
}
