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

#[test]
fn replay_matches_physical_and_wire_references() {
    // A one-second pulse at 6 N moves the unit mass 3 m and leaves it at 6 m/s.
    let positions = [0.0, 3.0, 9.0];
    let velocities = [0.0, 6.0, 6.0];
    replay(COMMANDS, |input_tick, simulation, wire| {
        let tick = simulation.clock.tick;
        assert_eq!(tick, input_tick as u64 + 1, "input tick {input_tick}");
        assert_eq!(simulation.clock.time_ns, (tick + 2) * 1_000_000_000);
        assert_eq!(simulation.body.pos_ned, [positions[input_tick], 0.0, 0.0]);
        assert_eq!(simulation.body.vel_b, [velocities[input_tick], 0.0, 0.0]);
        assert_eq!(simulation.body.quat_nb, [1.0, 0.0, 0.0, 0.0]);
        assert_eq!(simulation.body.omega_b, [0.0; 3]);
        assert_eq!(
            wire, WIRE_REFERENCE[input_tick],
            "input tick {input_tick}, wire"
        );
    });
}
