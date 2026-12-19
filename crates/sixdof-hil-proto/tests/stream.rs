use sixdof_hil_proto::{
    cobs, records,
    stream::{StreamDecoder, StreamError},
};

fn frame(payload: &[u8]) -> Vec<u8> {
    let mut protected = vec![0; payload.len() + 4];
    records::encode(payload, &mut protected).unwrap();
    cobs_frame(&protected)
}

fn cobs_frame(protected: &[u8]) -> Vec<u8> {
    let mut wire = vec![0; cobs::encoded_len(protected).unwrap()];
    cobs::encode(protected, &mut wire).unwrap();
    wire
}

#[test]
fn reconstructs_concatenated_records_at_every_split() {
    let tick = 256_u64.to_le_bytes();
    let payloads: [&[u8]; 2] = [&tick, &[]];
    let wire: Vec<_> = payloads.into_iter().flat_map(frame).collect();

    for split in 0..=wire.len() {
        let mut encoded = [0; 14];
        let mut decoded = [0; 12];
        let mut decoder = StreamDecoder::new(&mut encoded, &mut decoded);
        let mut expected = payloads.into_iter();
        for chunk in [&wire[..split], &wire[split..]] {
            decoder.push(chunk, |outcome| {
                assert_eq!(outcome.unwrap(), expected.next().unwrap(), "split {split}");
            });
        }
        assert_eq!(expected.next(), None, "split {split}");
    }
}

#[test]
fn recovers_from_malformed_frames_in_the_same_chunk() {
    let tick = 257_u64.to_le_bytes();
    let valid = frame(&tick);
    let mut damaged = [0; 12];
    records::encode(&tick, &mut damaged).unwrap();
    damaged[11] ^= 1;
    let bad_crc = cobs_frame(&damaged);
    let short_record = cobs_frame(&[1, 2, 3]);
    let cases = [
        (
            &[3, 1, 0][..],
            StreamError::Cobs(cobs::CobsError::MalformedRecord),
        ),
        (
            &bad_crc[..],
            StreamError::Record(records::RecordError::Crc32cMismatch),
        ),
        (
            &short_record[..],
            StreamError::Record(records::RecordError::TruncatedRecord),
        ),
    ];
    let mut encoded = [0; 14];
    let mut decoded = [0; 12];
    let mut decoder = StreamDecoder::new(&mut encoded, &mut decoded);

    for (bad, error) in cases {
        let wire = [bad, &valid].concat();
        let mut expected = [Err(error), Ok(tick.as_slice())].into_iter();
        decoder.push(&wire, |outcome| {
            assert_eq!(outcome, expected.next().unwrap());
        });
        assert_eq!(expected.next(), None);
    }
}

#[test]
fn discards_oversized_frames_and_accepts_exact_capacity() {
    let tick = 258_u64.to_le_bytes();
    let valid = frame(&tick);
    let oversized = frame(&[1; 9]);
    assert_eq!(valid.len(), 14);
    assert_eq!(oversized.len(), 15);

    for (encoded_capacity, error) in [
        (14, StreamError::EncodedFrameTooLong),
        (
            15,
            StreamError::Cobs(cobs::CobsError::BufferTooSmall { required: 13 }),
        ),
    ] {
        let mut encoded = [0; 15];
        let mut decoded = [0; 12];
        let mut decoder = StreamDecoder::new(&mut encoded[..encoded_capacity], &mut decoded);
        let mut expected = [Err(error), Ok(tick.as_slice())].into_iter();

        for byte in oversized.iter().chain(&valid) {
            let outcome = decoder.push_byte(*byte);
            if *byte == 0 {
                assert_eq!(outcome, expected.next());
            } else {
                assert_eq!(outcome, None);
            }
        }
        assert_eq!(expected.next(), None);
    }
}

#[test]
fn ignores_a_valid_looking_suffix_until_the_overflow_delimiter() {
    let valid = frame(&[]);
    let mut encoded = [0; 6];
    let mut decoded = [0; 4];
    let mut decoder = StreamDecoder::new(&mut encoded, &mut decoded);

    decoder.push(&[1; 7], |_| panic!("no delimiter"));
    let wire = [&valid[..], &valid[..]].concat();
    let mut expected = [Err(StreamError::EncodedFrameTooLong), Ok(&[][..])].into_iter();
    decoder.push(&wire, |outcome| {
        assert_eq!(outcome, expected.next().unwrap())
    });
    assert_eq!(expected.next(), None);
}
