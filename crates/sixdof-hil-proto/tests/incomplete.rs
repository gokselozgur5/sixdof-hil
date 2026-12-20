use sixdof_hil_proto::{
    cobs, records,
    stream::{StreamDecoder, StreamError, StreamFinish},
};

fn frame(payload: &[u8]) -> Vec<u8> {
    let mut protected = vec![0; payload.len() + 4];
    records::encode(payload, &mut protected).unwrap();
    let mut wire = vec![0; cobs::encoded_len(&protected).unwrap()];
    cobs::encode(&protected, &mut wire).unwrap();
    wire
}

#[test]
fn distinguishes_clean_eof_from_partial_code_or_checksum() {
    let complete = frame(&[]);
    assert_eq!(complete, [1, 1, 1, 1, 1, 0]);

    let mut encoded = [0; 16];
    let mut decoded = [0; 16];
    let mut decoder = StreamDecoder::new(&mut encoded, &mut decoded);
    decoder.push(&complete, |outcome| {
        assert_eq!(outcome.unwrap(), &[][..]);
    });
    assert_eq!(decoder.finish(), StreamFinish::Complete);

    let mut encoded = [0; 16];
    let mut decoded = [0; 16];
    let mut decoder = StreamDecoder::new(&mut encoded, &mut decoded);
    decoder.push(&[2], |_| panic!("partial code has no delimiter"));
    assert_eq!(
        decoder.finish(),
        StreamFinish::Incomplete {
            offset: 0,
            error: StreamError::Cobs(cobs::CobsError::MalformedRecord),
        }
    );

    let mut encoded = [0; 16];
    let mut decoded = [0; 16];
    let mut decoder = StreamDecoder::new(&mut encoded, &mut decoded);
    decoder.push(&complete[..1], |_| panic!("partial checksum has no delimiter"));
    assert_eq!(
        decoder.finish(),
        StreamFinish::Incomplete {
            offset: 0,
            error: StreamError::Record(records::RecordError::TruncatedRecord),
        }
    );
}
