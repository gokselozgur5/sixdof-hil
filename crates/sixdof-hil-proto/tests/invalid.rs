use sixdof_dynamics::SimError;
use sixdof_hil_proto::{
    ack::Ack,
    cobs::{self, CobsError},
    header::{FrameKind, Header},
    lockstep::{Lockstep, LockstepError},
    records::RecordError,
    stream::{StreamDecoder, StreamError},
    wire::{HilWireFrame, WireError},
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

const ACK_TICK: u64 = 0x1234;
// Version 1 acknowledgment with payload 5a a5 and CRC-32C 0xf4e2ad9b.
const ACK_FRAME: &[u8; 18] =
    b"\x05\x01\x02\x34\x12\x01\x01\x01\x01\x01\x07\x5a\xa5\x9b\xad\xe2\xf4\x00";

fn assert_wire_rejected_then_retries(wire: &[u8], error: WireError) {
    let tick = ACK_TICK;
    let command = HilWireFrame {
        header: Header {
            kind: FrameKind::Command,
            tick,
        },
        payload: b"\x10\x20",
    };
    let mut exchange = Lockstep::new(tick);
    exchange.queue(command).unwrap();
    let mut accepted = 0;
    let mut scratch = [0xa5; 32];
    let mut receive =
        |bytes: &[u8], exchange: &mut Lockstep<HilWireFrame<'static>>, accepted: &mut usize| {
            HilWireFrame::decode_cobs_crc32c(bytes, exchange.tick(), &mut scratch).map(|frame| {
                *accepted += 1;
                assert_eq!(
                    frame.header.kind,
                    FrameKind::Acknowledgment,
                    "frame {bytes:02x?}"
                );
                assert_eq!(frame.payload, b"\x5a\xa5", "frame {bytes:02x?}");
                exchange.acknowledge(Ack {
                    tick: frame.header.tick,
                })
            })
        };
    let result = receive(wire, &mut exchange, &mut accepted);
    assert_eq!(
        result,
        Err(error),
        "frame {wire:02x?}, expected tick {tick}"
    );
    assert_eq!(accepted, 0, "frame {wire:02x?}");
    assert_eq!(exchange.tick(), tick, "frame {wire:02x?}");
    assert_eq!(exchange.pending(), Some(&command), "frame {wire:02x?}");

    assert_eq!(
        receive(ACK_FRAME, &mut exchange, &mut accepted),
        Ok(Ok(Some(command))),
        "retry after frame {wire:02x?}"
    );
    assert_eq!(accepted, 1, "retry after frame {wire:02x?}");
    assert_eq!(exchange.tick(), tick + 1, "retry after frame {wire:02x?}");
    assert_eq!(exchange.pending(), None, "retry after frame {wire:02x?}");

    let next_command = HilWireFrame {
        header: Header {
            tick: tick + 1,
            ..command.header
        },
        ..command
    };
    exchange.queue(next_command).unwrap();
    assert_eq!(
        receive(ACK_FRAME, &mut exchange, &mut accepted),
        Err(WireError::Simulation(SimError::OutOfOrderTick)),
        "duplicate acknowledgment after retry for frame {wire:02x?}"
    );
    assert_eq!(
        accepted, 1,
        "duplicate acknowledgment after frame {wire:02x?}"
    );
    assert_eq!(
        exchange.tick(),
        tick + 1,
        "duplicate acknowledgment after frame {wire:02x?}"
    );
    assert_eq!(
        exchange.pending(),
        Some(&next_command),
        "duplicate acknowledgment after frame {wire:02x?}"
    );
}

#[test]
fn wire_rejects_malformed_cobs() {
    let error = WireError::Simulation(SimError::MalformedCobsFrame);
    assert_wire_rejected_then_retries(&ACK_FRAME[..ACK_FRAME.len() - 1], error);
    let mut interior_zero = *ACK_FRAME;
    interior_zero[1] = 0;
    assert_wire_rejected_then_retries(&interior_zero, error);
    let mut bad_pointer = *ACK_FRAME;
    bad_pointer[0] = 0xff;
    assert_wire_rejected_then_retries(&bad_pointer, error);
}

#[test]
fn wire_rejects_checksum_bit_flips() {
    let error = WireError::Simulation(SimError::Crc32cMismatch);
    // Offsets 11 and 13 start the payload and checksum within the last COBS run.
    for (index, masks) in [(11, [0x01, 0x03]), (13, [0x04, 0x0f])] {
        for mask in masks {
            let mut wire = *ACK_FRAME;
            wire[index] ^= mask;
            assert_wire_rejected_then_retries(&wire, error);
        }
    }
}

#[test]
fn wire_rejects_every_short_header_with_checksum() {
    // Prefixes of the acknowledgment header of lengths zero through nine,
    // each with its own valid little-endian CRC-32C trailer.
    let frames: [&[u8]; 10] = [
        b"\x01\x01\x01\x01\x01\x00",
        b"\x06\x01\x52\xd0\x16\xa0\x00",
        b"\x07\x01\x02\x52\x9f\xf8\x03\x00",
        b"\x08\x01\x02\x34\x44\xdf\x19\x15\x00",
        b"\x09\x01\x02\x34\x12\xb5\x77\xec\x25\x00",
        b"\x05\x01\x02\x34\x12\x05\xf3\xd9\xbc\xd5\x00",
        b"\x05\x01\x02\x34\x12\x01\x05\x09\x73\x96\xb2\x00",
        b"\x05\x01\x02\x34\x12\x01\x01\x05\xee\x1e\x7d\x2a\x00",
        b"\x05\x01\x02\x34\x12\x01\x01\x01\x05\x72\x39\x1f\x1d\x00",
        b"\x05\x01\x02\x34\x12\x01\x01\x01\x01\x05\x92\x68\xc3\xc2\x00",
    ];
    for wire in frames {
        assert_wire_rejected_then_retries(wire, WireError::Simulation(SimError::BufferTooSmall));
    }
}

#[test]
fn wire_rejects_stale_and_skipped_ticks() {
    // The acknowledgments carry ticks 0x1232 and 0x1236, respectively.
    let error = WireError::Simulation(SimError::OutOfOrderTick);
    for wire in [
        b"\x05\x01\x02\x32\x12\x01\x01\x01\x01\x01\x07\x5a\xa5\xa7\x59\xcf\x44\x00",
        b"\x05\x01\x02\x36\x12\x01\x01\x01\x01\x01\x07\x5a\xa5\x20\x2c\xa2\x67\x00",
    ] {
        assert_wire_rejected_then_retries(wire, error);
    }
}

#[test]
fn wire_rejects_unknown_version_and_kind() {
    // Both records have valid checksums for their modified headers.
    let version_two = b"\x05\x02\x02\x34\x12\x01\x01\x01\x01\x01\x07\x5a\xa5\xcb\xd1\x70\xa7\x00";
    let kind_127 = b"\x05\x01\x7f\x34\x12\x01\x01\x01\x01\x01\x07\x5a\xa5\x9e\x49\xad\x0c\x00";
    assert_wire_rejected_then_retries(version_two, WireError::UnsupportedVersion(2));
    assert_wire_rejected_then_retries(kind_127, WireError::UnknownKind(127));
}
