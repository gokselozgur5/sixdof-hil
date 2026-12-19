use sixdof_gnss_proto::navigation::UbxNavPvt;
use sixdof_gnss_proto::ubx::{decode_nav_pvt, UbxError, UbxParser};

// UBX-21046737 NAV-PVT, with independently calculated CK_A/CK_B of 87 FF.
const FIX: [u8; 100] = [
    0xb5, 0x62, 0x01, 0x07, 0x5c, 0x00, 0x35, 0xa4, 0x9a, 0x14, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x03, 0x81, 0x00, 0x00, 0x2e, 0xfd,
    0x69, 0xb6, 0x14, 0x0c, 0x3a, 0x1b, 0x40, 0xe2, 0x01, 0x00, 0x66, 0x56, 0x01, 0x00, 0x00, 0x00,
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0xd2, 0x04, 0x00, 0x00, 0xd2, 0xe9, 0xff, 0xff, 0x70, 0xfc,
    0xff, 0xff, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
    0x00, 0x00, 0x00, 0x00, 0x80, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
    0x00, 0x00, 0x87, 0xff,
];

const EXPECTED_FIX: UbxNavPvt = UbxNavPvt {
    itow_ms: 345_678_901,
    fix_type: 3,
    gnss_fix_ok: true,
    invalid_llh: false,
    longitude_e7: -1_234_567_890,
    latitude_e7: 456_789_012,
    height_mm: 123_456,
    height_msl_mm: 87_654,
    velocity_ned_mm_s: [1_234, -5_678, -912],
};

#[test]
fn golden_record_decodes_at_every_split() {
    assert_eq!(decode_nav_pvt(&FIX), Ok(EXPECTED_FIX));
    for split in 0..=FIX.len() {
        let mut parser = UbxParser::default();
        let mut events = Vec::new();
        parser.feed(&FIX[..split], |event| events.push(event));
        assert_eq!(events.len(), usize::from(split == FIX.len()));
        parser.feed(&FIX[split..], |event| events.push(event));
        assert_eq!(events, [Ok(EXPECTED_FIX)], "split at byte {split}");
        assert_eq!(parser.finish(), Ok(()));
    }
}

// Zero measurements with the fix and LLH validity bits independently set.
const NO_FIX: [u8; 100] = [
    0xb5, 0x62, 0x01, 0x07, 0x5c, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x80, 0x00, 0x00, 0x00, 0x00,
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
    0x00, 0x00, 0x00, 0x00, 0x81, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
    0x00, 0x00, 0x65, 0x4f,
];

const EXPECTED_NO_FIX: UbxNavPvt = UbxNavPvt {
    itow_ms: 0,
    fix_type: 0,
    gnss_fix_ok: false,
    invalid_llh: true,
    longitude_e7: 0,
    latitude_e7: 0,
    height_mm: 0,
    height_msl_mm: 0,
    velocity_ned_mm_s: [0; 3],
};

#[test]
fn adjacent_records_follow_garbage_and_preserve_invalid_zero_values() {
    let stream = [&[0xff, 0xb5, 0x62, 0x00, 0xb5][..], &NO_FIX, &FIX].concat();
    let mut parser = UbxParser::default();
    let mut events = Vec::new();
    for byte in stream {
        parser.feed(&[byte], |event| events.push(event));
    }
    assert_eq!(events, [Ok(EXPECTED_NO_FIX), Ok(EXPECTED_FIX)]);
    assert_eq!(parser.finish(), Ok(()));
}

#[test]
fn damaged_frame_is_rejected_before_the_next_record() {
    for damaged_byte in [30, 98, 99] {
        let mut damaged = FIX;
        damaged[damaged_byte] ^= 1;
        let stream = [&damaged[..], &NO_FIX].concat();
        let mut parser = UbxParser::default();
        let mut events = Vec::new();
        parser.feed(&stream, |event| events.push(event));
        assert_eq!(
            events,
            [Err(UbxError::ChecksumMismatch), Ok(EXPECTED_NO_FIX)]
        );
        assert_eq!(parser.finish(), Ok(()));
    }
}

#[test]
fn truncated_frame_recovers_a_header_already_buffered() {
    let stream = [&FIX[..99], &NO_FIX].concat();
    let mut parser = UbxParser::default();
    let mut events = Vec::new();
    parser.feed(&stream, |event| events.push(event));
    assert_eq!(
        events,
        [Err(UbxError::ChecksumMismatch), Ok(EXPECTED_NO_FIX)]
    );
    assert_eq!(parser.finish(), Ok(()));
}

#[test]
fn oversized_payload_is_rejected_at_the_header() {
    let mut parser = UbxParser::default();
    let mut events = Vec::new();
    parser.feed(&[0xb5, 0x62, 0x01, 0x07, 0xff, 0xff], |event| {
        events.push(event)
    });
    assert_eq!(events, [Err(UbxError::InvalidPayloadLength(u16::MAX))]);
    events.clear();
    parser.feed(&FIX, |event| events.push(event));
    assert_eq!(events, [Ok(EXPECTED_FIX)]);
    assert_eq!(parser.finish(), Ok(()));
}

#[test]
fn end_of_stream_reports_each_incomplete_prefix_and_allows_reuse() {
    let mut parser = UbxParser::default();
    for end in 1..FIX.len() {
        parser.feed(&FIX[..end], |event| panic!("unexpected event {event:?}"));
        assert_eq!(parser.finish(), Err(UbxError::Truncated), "end at {end}");
        assert_eq!(parser.finish(), Ok(()));
    }

    let mut events = Vec::new();
    parser.feed(&FIX, |event| events.push(event));
    assert_eq!(events, [Ok(EXPECTED_FIX)]);
}

#[test]
fn reset_drops_a_pending_frame_before_a_seek() {
    let mut parser = UbxParser::default();
    parser.feed(&FIX[..70], |event| panic!("unexpected event {event:?}"));
    parser.reset();

    let mut events = Vec::new();
    parser.feed(&NO_FIX, |event| events.push(event));
    assert_eq!(events, [Ok(EXPECTED_NO_FIX)]);
    assert_eq!(parser.finish(), Ok(()));
}

#[test]
fn single_frame_decoder_requires_the_tag_and_exact_record_size() {
    assert_eq!(decode_nav_pvt(&FIX[..99]), Err(UbxError::Truncated));
    assert_eq!(decode_nav_pvt(&FIX[1..]), Err(UbxError::InvalidHeader));
    let trailing = [&FIX[..], &[0]].concat();
    assert_eq!(decode_nav_pvt(&trailing), Err(UbxError::TrailingBytes));
}
