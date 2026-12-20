#![forbid(unsafe_code)]

use sixdof_hil_proto::{
    header::FrameKind,
    wire::HilWireFrame,
};

struct ArchivedFrame {
    wire: &'static [u8],
    tick: u64,
    observation: &'static [u8],
}

// Version 1 commands with one-byte force observations at ticks 0, 1 and 2.
const ARCHIVED_COMMANDS: [ArchivedFrame; 3] = [
    ArchivedFrame {
        wire: &[3, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 5, 156, 58, 246, 246, 0],
        tick: 0,
        observation: &[0],
    },
    ArchivedFrame {
        wire: &[4, 1, 1, 1, 1, 1, 1, 1, 1, 1, 6, 6, 60, 11, 105, 36, 0],
        tick: 1,
        observation: &[6],
    },
    ArchivedFrame {
        wire: &[4, 1, 1, 2, 1, 1, 1, 1, 1, 1, 1, 5, 253, 224, 103, 27, 0],
        tick: 2,
        observation: &[0],
    },
];

fn decode_archived(frame: &ArchivedFrame) -> (u64, Vec<u8>) {
    let mut scratch = [0; 32];
    let decoded = HilWireFrame::decode_cobs_crc32c(frame.wire, frame.tick, &mut scratch)
        .unwrap_or_else(|error| panic!("archived tick {}: {error}", frame.tick));
    assert_eq!(decoded.header.kind, FrameKind::Command);
    (decoded.header.tick, decoded.payload.to_vec())
}

#[test]
fn archived_commands_match_independent_tick_and_observation() {
    for expected in &ARCHIVED_COMMANDS {
        let (tick, observation) = decode_archived(expected);
        assert_eq!(tick, expected.tick, "tick {}", expected.tick);
        assert_eq!(observation, expected.observation, "tick {}", expected.tick);
    }
}
