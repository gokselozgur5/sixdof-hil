#![forbid(unsafe_code)]

use sixdof_cli::{Scenario, Simulation};
use sixdof_dynamics::{MassProperties, SimError, Wrench};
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

const SCENARIO: &str = r#"
seed = 42
start_time = { value = 2, unit = "s" }
time_step = { value = 1, unit = "s" }
sensors = [{ id = "imu", period = { value = 1, unit = "s" } }]
"#;

fn controller_stub(force: u8) -> Wrench {
    Wrench {
        force_b: [f64::from(force), 0.0, 0.0],
        torque_b: [0.0; 3],
    }
}

fn replay(commands: [u8; 3], mut observe: impl FnMut(usize, &Simulation, &[u8])) {
    let scenario = Scenario::from_toml(SCENARIO).expect("valid replay scenario");
    let mut simulation = Simulation::free_fall(&scenario).expect("valid initial state");
    let mass = MassProperties::new(1.0, [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]])
        .expect("valid unit mass and inertia");

    for (input_tick, force) in commands.into_iter().enumerate() {
        let wire = encode_command(simulation.clock.tick, force)
            .unwrap_or_else(|error| panic!("input tick {input_tick}, wire: {error:?}"));
        simulation
            .body
            .step(
                &mut simulation.clock,
                &mass,
                controller_stub(force),
                [0.0; 3],
            )
            .unwrap_or_else(|error| panic!("input tick {input_tick}: {error:?}"));
        observe(input_tick, &simulation, &wire);
    }
}

fn state_fields(simulation: &Simulation) -> [(&'static str, [u8; 8]); 16] {
    let clock = simulation.clock;
    let body = simulation.body;
    [
        ("clock.tick", clock.tick.to_le_bytes()),
        ("clock.time_ns", clock.time_ns.to_le_bytes()),
        ("clock.dt_ns", clock.dt_ns.to_le_bytes()),
        ("pos_ned[0]", body.pos_ned[0].to_le_bytes()),
        ("pos_ned[1]", body.pos_ned[1].to_le_bytes()),
        ("pos_ned[2]", body.pos_ned[2].to_le_bytes()),
        ("vel_b[0]", body.vel_b[0].to_le_bytes()),
        ("vel_b[1]", body.vel_b[1].to_le_bytes()),
        ("vel_b[2]", body.vel_b[2].to_le_bytes()),
        ("quat_nb[0]", body.quat_nb[0].to_le_bytes()),
        ("quat_nb[1]", body.quat_nb[1].to_le_bytes()),
        ("quat_nb[2]", body.quat_nb[2].to_le_bytes()),
        ("quat_nb[3]", body.quat_nb[3].to_le_bytes()),
        ("omega_b[0]", body.omega_b[0].to_le_bytes()),
        ("omega_b[1]", body.omega_b[1].to_le_bytes()),
        ("omega_b[2]", body.omega_b[2].to_le_bytes()),
    ]
}

#[test]
fn replay_matches_physical_and_wire_references() {
    // A one-second pulse at 6 N moves the unit mass 3 m and leaves it at 6 m/s.
    let positions = [0.0_f64, 3.0, 9.0];
    let velocities = [0.0_f64, 6.0, 6.0];
    replay(COMMANDS, |input_tick, simulation, wire| {
        let tick = input_tick as u64 + 1;
        let mut expected = [[0; 8]; 16];
        expected[0] = tick.to_le_bytes();
        expected[1] = ((tick + 2) * 1_000_000_000).to_le_bytes();
        expected[2] = 1_000_000_000_u64.to_le_bytes();
        expected[3] = positions[input_tick].to_le_bytes();
        expected[6] = velocities[input_tick].to_le_bytes();
        expected[9] = 1.0_f64.to_le_bytes();
        for ((field, actual), expected) in state_fields(simulation).into_iter().zip(expected) {
            assert_eq!(actual, expected, "input tick {input_tick}, {field}");
        }
        assert_eq!(
            wire, WIRE_REFERENCE[input_tick],
            "input tick {input_tick}, wire"
        );
    });
}

struct Sample {
    state: [(&'static str, [u8; 8]); 16],
    wire: Vec<u8>,
}

fn trace(commands: [u8; 3]) -> Vec<Sample> {
    let mut samples = Vec::new();
    replay(commands, |_, simulation, wire| {
        samples.push(Sample {
            state: state_fields(simulation),
            wire: wire.to_vec(),
        });
    });
    samples
}

#[derive(Debug, PartialEq, Eq)]
struct Mismatch {
    input_tick: usize,
    field: &'static str,
}

fn first_mismatch(reference: &[Sample], actual: &[Sample]) -> Option<Mismatch> {
    for (input_tick, (reference, actual)) in reference.iter().zip(actual).enumerate() {
        for ((field, expected), (_, bytes)) in reference.state.iter().zip(actual.state) {
            if *expected != bytes {
                return Some(Mismatch { input_tick, field });
            }
        }
        if reference.wire != actual.wire {
            return Some(Mismatch {
                input_tick,
                field: "wire",
            });
        }
    }
    (reference.len() != actual.len()).then_some(Mismatch {
        input_tick: reference.len().min(actual.len()),
        field: "trace length",
    })
}

#[test]
fn identical_scenarios_and_inputs_replay_byte_for_byte() {
    assert_eq!(first_mismatch(&trace(COMMANDS), &trace(COMMANDS)), None);
}

#[test]
fn one_tick_force_change_reports_first_mismatching_field() {
    let baseline = trace(COMMANDS);
    for input_tick in 0..COMMANDS.len() {
        let mut commands = COMMANDS;
        commands[input_tick] += 6;
        let changed = trace(commands);

        assert_eq!(
            first_mismatch(&baseline, &changed),
            Some(Mismatch {
                input_tick,
                field: "pos_ned[0]",
            })
        );
        assert_ne!(
            baseline[input_tick].wire, changed[input_tick].wire,
            "input tick {input_tick}, wire"
        );
    }
}
