use sixdof_hil_proto::{
    ack::Ack,
    cobs::{self, CobsError},
    lockstep::{Lockstep, LockstepError},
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
    let unterminated = &EMPTY_FRAME[..EMPTY_FRAME.len() - 1];
    let mut destination = [0xa5; 16];
    assert_eq!(
        cobs::decode(unterminated, &mut destination),
        Err(CobsError::MalformedRecord),
        "frame {unterminated:02x?}"
    );
    assert_eq!(destination, [0xa5; 16], "frame {unterminated:02x?}");

    let mut encoded = [0; 16];
    let mut decoded = [0; 16];
    let mut decoder = StreamDecoder::new(&mut encoded, &mut decoded);
    decoder.push(unterminated, |outcome| {
        panic!("frame {unterminated:02x?} produced {outcome:?} before its delimiter")
    });
    assert_eq!(decoder.push_byte(0), Some(Ok(&[][..])));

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

    // CRC-32C of ASCII "123456789" is 0xe3069283.
    let valid = *b"\x0e123456789\x83\x92\x06\xe3\x00";
    let mismatch = StreamError::Record(RecordError::Crc32cMismatch);
    for index in 1..valid.len() - 1 {
        for mask in [1, 2, 4, 8, 16, 32, 64, 128, 3] {
            let mut wire = valid;
            wire[index] ^= mask;
            // An inserted zero changes framing, so this would no longer isolate CRC validation.
            if wire[index] != 0 {
                assert_rejected_then_recovers(&wire, mismatch);
            }
        }
    }
}

#[test]
fn out_of_order_acknowledgments_leave_pending_command_unchanged() {
    let cases = [
        (40, Ok(None)),
        (41, Ok(None)),
        (
            43,
            Err(LockstepError::FutureAck {
                expected: 42,
                received: 43,
            }),
        ),
        (
            u64::MAX,
            Err(LockstepError::FutureAck {
                expected: 42,
                received: u64::MAX,
            }),
        ),
    ];
    for (tick, expected) in cases {
        let mut exchange = Lockstep::new(41);
        exchange.queue(7).unwrap();
        assert_eq!(exchange.acknowledge(Ack { tick: 41 }), Ok(Some(7)));
        exchange.queue(19).unwrap();

        assert_eq!(
            exchange.acknowledge(Ack { tick }),
            expected,
            "reply tick {tick}"
        );
        assert_eq!(exchange.tick(), 42, "reply tick {tick}");
        assert_eq!(exchange.pending(), Some(&19), "reply tick {tick}");

        assert_eq!(
            exchange.acknowledge(Ack { tick: 42 }),
            Ok(Some(19)),
            "retry after reply tick {tick}"
        );
        assert_eq!(exchange.tick(), 43, "retry after reply tick {tick}");
        assert_eq!(exchange.pending(), None, "retry after reply tick {tick}");
    }
}
