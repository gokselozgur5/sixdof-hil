use sixdof_hil_proto::{crc::crc32c, records};

const PAYLOAD: &[u8] = b"123456789";
const RECORD: &[u8; 13] = b"123456789\x83\x92\x06\xe3";

#[test]
fn matches_castagnoli_check_value_and_wire_bytes() {
    assert_eq!(crc32c(PAYLOAD), 0xe306_9283);

    let mut destination = [0xa5; 16];
    let written = records::encode(PAYLOAD, &mut destination).unwrap();
    assert_eq!(written, RECORD.len());
    assert_eq!(&destination[..written], &RECORD[..]);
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

#[test]
fn rejects_every_single_bit_flip_in_payload_or_trailer() {
    for offset in 0..RECORD.len() {
        for bit in 0..8 {
            let mut damaged = *RECORD;
            damaged[offset] ^= 1 << bit;
            assert_eq!(
                records::decode(&damaged),
                Err(records::RecordError::Crc32cMismatch)
            );
        }
    }
}

#[test]
fn rejects_trailers_shorter_than_four_bytes() {
    for length in 0..4 {
        assert_eq!(
            records::decode(&[0; 4][..length]),
            Err(records::RecordError::TruncatedRecord)
        );
    }
}

#[test]
fn insufficient_capacity_leaves_destination_unchanged() {
    let mut destination = [0xa5; 12];
    assert_eq!(
        records::encode(PAYLOAD, &mut destination),
        Err(records::RecordError::BufferTooSmall {
            required: RECORD.len(),
        })
    );
    assert_eq!(destination, [0xa5; 12]);
}
