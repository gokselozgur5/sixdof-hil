use sixdof_hil_proto::{
    cobs::CobsError,
    records::RecordError,
    stream::{StreamDecoder, StreamError},
};

// The empty payload has a zero CRC-32C, encoded as four COBS zero runs.
const EMPTY_FRAME: &[u8] = &[1, 1, 1, 1, 1, 0];

fn assert_rejected_then_recovers(wire: &[u8], error: StreamError) {
    let mut encoded = [0; 16];
    let mut decoded = [0; 16];
    let mut decoder = StreamDecoder::new(&mut encoded, &mut decoded);
    let mut applied = 0;
    let mut callbacks = 0;
    decoder.push(wire, |outcome| {
        callbacks += 1;
        let result = outcome.map(|_| applied += 1);
        assert_eq!(result, Err(error), "frame {wire:02x?}");
    });
    assert_eq!(callbacks, 1, "frame {wire:02x?}");
    assert_eq!(applied, 0, "frame {wire:02x?}");

    decoder.push(EMPTY_FRAME, |outcome| {
        assert_eq!(outcome, Ok(&[][..]), "retry after frame {wire:02x?}");
        applied += 1;
    });
    assert_eq!(applied, 1, "retry after frame {wire:02x?}");
}

#[test]
fn malformed_frames_leave_application_state_unchanged() {
    let malformed = StreamError::Cobs(CobsError::MalformedRecord);
    for wire in [&[0][..], &[3, 1, 0]] {
        assert_rejected_then_recovers(wire, malformed);
    }

    let truncated = StreamError::Record(RecordError::TruncatedRecord);
    for len in 0..4 {
        let mut wire = [1; 5];
        wire[len + 1] = 0;
        assert_rejected_then_recovers(&wire[..len + 2], truncated);
    }
}
