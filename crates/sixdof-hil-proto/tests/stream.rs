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
