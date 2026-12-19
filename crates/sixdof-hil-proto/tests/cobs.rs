use sixdof_hil_proto::cobs::{decode, decoded_len, encode, encoded_len};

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
