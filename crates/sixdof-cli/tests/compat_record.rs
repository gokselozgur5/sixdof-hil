#![forbid(unsafe_code)]

use sixdof_hil_proto::{
    header::FrameKind,
    wire::HilWireFrame,
};

// Version 1 command at tick 0 with a one-byte observation of 0 N.
const ARCHIVED_COMMAND: &[u8] = &[3, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 5, 156, 58, 246, 246, 0];

#[test]
fn archived_command_matches_independent_tick_and_observation() {
    let mut scratch = [0; 32];
    let frame = HilWireFrame::decode_cobs_crc32c(ARCHIVED_COMMAND, 0, &mut scratch)
        .expect("archived version 1 command");
    assert_eq!(frame.header.kind, FrameKind::Command);
    assert_eq!(frame.header.tick, 0);
    assert_eq!(frame.payload, &[0]);
}
