#![forbid(unsafe_code)]

use sixdof_dynamics::SimError;
use sixdof_hil_proto::{
    header::{FrameKind, Header},
    wire::HilWireFrame,
};

const COMMANDS: [u8; 3] = [0, 6, 0];

// Version 1 command header, one force byte, little-endian CRC-32C, and COBS delimiter.
const WIRE_REFERENCE: [[u8; 17]; 3] = [
    [3, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 5, 156, 58, 246, 246, 0],
    [4, 1, 1, 1, 1, 1, 1, 1, 1, 1, 6, 6, 60, 11, 105, 36, 0],
    [4, 1, 1, 2, 1, 1, 1, 1, 1, 1, 1, 5, 253, 224, 103, 27, 0],
];

fn encode_command(tick: u64, force: u8) -> Result<Vec<u8>, SimError> {
    let frame = HilWireFrame {
        header: Header {
            kind: FrameKind::Command,
            tick,
        },
        payload: &[force],
    };
    let mut scratch = [0; 15];
    let mut wire = [0; 17];
    let len = frame.encode_cobs_crc32c(&mut scratch, &mut wire)?;
    Ok(wire[..len].to_vec())
}

#[test]
fn command_frames_match_version_one_reference() {
    for (tick, (force, expected)) in COMMANDS.into_iter().zip(WIRE_REFERENCE).enumerate() {
        let wire = encode_command(tick as u64, force)
            .unwrap_or_else(|error| panic!("input tick {tick}: {error:?}"));
        assert_eq!(wire, expected, "input tick {tick}, wire");
    }
}
