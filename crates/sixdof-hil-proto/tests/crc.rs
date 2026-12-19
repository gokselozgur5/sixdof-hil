use sixdof_hil_proto::{crc::crc32c, records};

const PAYLOAD: &[u8] = b"123456789";
const RECORD: &[u8] = b"123456789\x83\x92\x06\xe3";

#[test]
fn matches_castagnoli_check_value_and_wire_bytes() {
    assert_eq!(crc32c(PAYLOAD), 0xe306_9283);

    let mut destination = [0xa5; 16];
    let written = records::encode(PAYLOAD, &mut destination).unwrap();
    assert_eq!(written, RECORD.len());
    assert_eq!(&destination[..written], RECORD);
    assert_eq!(&destination[written..], &[0xa5; 3]);
    assert_eq!(records::decode(RECORD), Ok(PAYLOAD));
}

#[test]
fn empty_payload_has_a_zero_checksum_trailer() {
    let mut destination = [0xa5; 4];
    assert_eq!(records::encode(b"", &mut destination), Ok(4));
    assert_eq!(destination, [0; 4]);
    assert_eq!(records::decode(&[0; 4]), Ok(&b""[..]));
}
