use sixdof_hil_proto::cobs::{decode, decoded_len, encode, encoded_len, CobsError};

fn assert_record(payload: &[u8], record: &[u8]) {
    assert_eq!(encoded_len(payload), Ok(record.len()));
    let mut encoded = vec![0xA5; record.len()];
    assert_eq!(encode(payload, &mut encoded), Ok(record.len()));
    assert_eq!(encoded, record);

    assert_eq!(decoded_len(record), Ok(payload.len()));
    let mut decoded = vec![0xA5; payload.len()];
    assert_eq!(decode(record, &mut decoded), Ok(payload.len()));
    assert_eq!(decoded, payload);
}

#[test]
fn round_trips_empty_and_zero_containing_payloads() {
    assert_record(&[], &[1, 0]);
    assert_record(&[0], &[1, 1, 0]);
    assert_record(&[7], &[2, 7, 0]);
    assert_record(&[0, 7, 0, 0, 8, 0], &[1, 2, 7, 1, 2, 8, 1, 0]);
}

#[test]
fn round_trips_at_full_block_boundaries() {
    let payload = [7; 508];
    let block = [&[255][..], &payload[..254]].concat();
    assert_record(&payload[..253], &[&[254], &payload[..253], &[0]].concat());
    assert_record(&payload[..254], &[block.as_slice(), &[0]].concat());
    assert_record(&payload[..255], &[block.as_slice(), &[2, 7, 0]].concat());
    assert_record(
        &payload,
        &[block.as_slice(), block.as_slice(), &[0]].concat(),
    );

    let with_zero = [&payload[..254], &[0]].concat();
    assert_record(&with_zero, &[block.as_slice(), &[1, 1, 0]].concat());
}

#[test]
fn insufficient_capacity_leaves_destinations_unchanged() {
    let mut encoded = [0xA5; 4];
    assert_eq!(
        encode(&[7, 0, 8], &mut encoded),
        Err(CobsError::BufferTooSmall { required: 5 })
    );
    assert_eq!(encoded, [0xA5; 4]);

    let mut decoded = [0xA5; 2];
    assert_eq!(
        decode(&[2, 7, 2, 8, 0], &mut decoded),
        Err(CobsError::BufferTooSmall { required: 3 })
    );
    assert_eq!(decoded, [0xA5; 2]);
}

#[test]
fn malformed_records_leave_the_destination_unchanged() {
    let malformed: &[&[u8]] = &[&[], &[0], &[2, 7, 3, 8, 0], &[3, 7, 0, 0], &[1, 0, 1, 0]];
    for &record in malformed {
        let mut destination = [0xA5; 8];
        assert_eq!(decoded_len(record), Err(CobsError::MalformedRecord));
        assert_eq!(
            decode(record, &mut destination),
            Err(CobsError::MalformedRecord)
        );
        assert_eq!(destination, [0xA5; 8]);
    }
}

#[test]
fn successful_calls_preserve_unused_capacity() {
    let mut encoded = [0xA5; 5];
    assert_eq!(encode(&[7], &mut encoded), Ok(3));
    assert_eq!(encoded, [2, 7, 0, 0xA5, 0xA5]);

    let mut decoded = [0xA5; 3];
    assert_eq!(decode(&encoded[..3], &mut decoded), Ok(1));
    assert_eq!(decoded, [7, 0xA5, 0xA5]);
}
