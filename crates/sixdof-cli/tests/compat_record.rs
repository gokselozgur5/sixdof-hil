#![forbid(unsafe_code)]

use sixdof_cli::{Scenario, Simulation};
use sixdof_hil_proto::{
    header::FrameKind,
    wire::{HilWireFrame, WireError},
};

#[derive(Clone, Copy)]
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

// Version 1 commands carrying little-endian f64 pressure observations.
const ARCHIVED_OBSERVATIONS: [ArchivedFrame; 3] = [
    ArchivedFrame {
        wire: &[
            3, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 9, 208, 188, 248, 64, 205, 175, 113, 173, 0,
        ],
        tick: 0,
        observation: &101325.0_f64.to_le_bytes(),
    },
    ArchivedFrame {
        wire: &[
            4, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 9, 200, 188, 248, 64, 232, 112, 93, 64, 0,
        ],
        tick: 1,
        observation: &101324.5_f64.to_le_bytes(),
    },
    ArchivedFrame {
        wire: &[
            4, 1, 1, 2, 1, 1, 1, 1, 1, 1, 13, 236, 81, 184, 30, 41, 241, 245, 64, 39, 103, 72, 137,
            0,
        ],
        tick: 2,
        observation: &89874.57_f64.to_le_bytes(),
    },
];

fn decode_archived(frame: &ArchivedFrame) -> (u64, Vec<u8>) {
    let mut scratch = [0; 32];
    let decoded = HilWireFrame::decode_cobs_crc32c(frame.wire, frame.tick, &mut scratch)
        .unwrap_or_else(|error| panic!("archived tick {}: {error}", frame.tick));
    assert_eq!(decoded.header.kind, FrameKind::Command);
    (decoded.header.tick, decoded.payload.to_vec())
}

#[derive(Debug, PartialEq, Eq)]
struct Mismatch {
    tick: u64,
    field: &'static str,
}

fn first_mismatch(frames: &[ArchivedFrame]) -> Option<Mismatch> {
    for expected in frames {
        let (tick, observation) = decode_archived(expected);
        if tick != expected.tick {
            return Some(Mismatch {
                tick: expected.tick,
                field: "tick",
            });
        }
        if observation != expected.observation {
            return Some(Mismatch {
                tick: expected.tick,
                field: "observation",
            });
        }
    }
    None
}

#[test]
fn archived_commands_match_independent_tick_and_observation() {
    assert_eq!(first_mismatch(&ARCHIVED_COMMANDS), None);
}

#[test]
fn archived_observations_match_independent_tick_and_payload() {
    assert_eq!(first_mismatch(&ARCHIVED_OBSERVATIONS), None);
}

#[test]
fn one_observation_byte_reports_the_smallest_mismatching_input() {
    let smallest = [ArchivedFrame {
        observation: &[1],
        ..ARCHIVED_COMMANDS[0]
    }];
    assert_eq!(
        first_mismatch(&smallest),
        Some(Mismatch {
            tick: 0,
            field: "observation",
        })
    );
}

// Checksums cover these version bytes. The last frame also has an unknown kind
// and a tick that does not match the expected value.
const INCOMPATIBLE_REVISIONS: [(&[u8], u8); 4] = [
    (
        &[1, 2, 1, 1, 1, 1, 1, 1, 1, 1, 1, 5, 93, 205, 135, 97, 0],
        0,
    ),
    (&[3, 2, 1, 1, 1, 1, 1, 1, 1, 1, 1, 5, 46, 84, 136, 74, 0], 2),
    (
        &[3, 255, 1, 1, 1, 1, 1, 1, 1, 1, 1, 5, 129, 182, 154, 85, 0],
        255,
    ),
    (
        &[4, 2, 255, 99, 1, 1, 1, 1, 1, 1, 6, 7, 142, 239, 237, 158, 0],
        2,
    ),
];

#[test]
fn incompatible_schema_revisions_are_reported_before_kind_or_tick() {
    for (wire, version) in INCOMPATIBLE_REVISIONS {
        let mut scratch = [0; 32];
        assert_eq!(
            HilWireFrame::decode_cobs_crc32c(wire, 0, &mut scratch),
            Err(WireError::UnsupportedVersion(version)),
            "version {version}"
        );
    }
}

fn free_fall() -> Simulation {
    let scenario = Scenario::from_toml(
        r#"
seed = 42
start_time = { value = 2, unit = "s" }
time_step = { value = 1, unit = "s" }
sensors = [{ id = "imu", period = { value = 1, unit = "s" } }]
"#,
    )
    .expect("valid scenario");
    Simulation::free_fall(&scenario).expect("valid initial state")
}

fn apply_decoded_command(simulation: &mut Simulation, wire: &[u8]) -> Result<(), WireError> {
    let mut scratch = [0; 32];
    HilWireFrame::decode_cobs_crc32c(wire, simulation.clock.tick, &mut scratch)?;
    simulation.step().expect("decoded command step");
    Ok(())
}

#[test]
fn incompatible_schema_revisions_leave_simulation_state_unchanged() {
    let mut simulation = free_fall();
    let clock = simulation.clock;
    let body = simulation.body;

    for (wire, version) in INCOMPATIBLE_REVISIONS {
        assert_eq!(
            apply_decoded_command(&mut simulation, wire),
            Err(WireError::UnsupportedVersion(version)),
            "version {version}"
        );
        assert_eq!(simulation.clock, clock, "version {version}");
        assert_eq!(simulation.body, body, "version {version}");
    }
}
