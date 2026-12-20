#![forbid(unsafe_code)]

use sixdof_cli::{
    locate_divergence, Scenario, Simulation, TraceTick, STATE_RECORD_LEN, TICK_RECORD_LEN,
    TRACE_BLOCK_TICKS, WIRE_FRAME_LEN,
};
use sixdof_dynamics::{MassProperties, SimError, Wrench};
use sixdof_hil_proto::{
    header::{FrameKind, Header},
    wire::HilWireFrame,
};

const SCENARIO: &str = r#"
seed = 42
start_time = { value = 2, unit = "s" }
time_step = { value = 1, unit = "s" }
sensors = [{ id = "imu", period = { value = 1, unit = "s" } }]
"#;

fn encode_command(tick: u64, force: u8) -> Result<[u8; WIRE_FRAME_LEN], SimError> {
    let frame = HilWireFrame {
        header: Header {
            kind: FrameKind::Command,
            tick,
        },
        payload: &[force],
    };
    let mut scratch = [0; 15];
    let mut wire = [0; WIRE_FRAME_LEN];
    let len = frame.encode_cobs_crc32c(&mut scratch, &mut wire)?;
    assert_eq!(len, WIRE_FRAME_LEN);
    Ok(wire)
}

fn state_record(simulation: &Simulation) -> [u8; STATE_RECORD_LEN] {
    let clock = simulation.clock;
    let body = simulation.body;
    let fields = [
        clock.tick.to_le_bytes(),
        clock.time_ns.to_le_bytes(),
        clock.dt_ns.to_le_bytes(),
        body.pos_ned[0].to_le_bytes(),
        body.pos_ned[1].to_le_bytes(),
        body.pos_ned[2].to_le_bytes(),
        body.vel_b[0].to_le_bytes(),
        body.vel_b[1].to_le_bytes(),
        body.vel_b[2].to_le_bytes(),
        body.quat_nb[0].to_le_bytes(),
        body.quat_nb[1].to_le_bytes(),
        body.quat_nb[2].to_le_bytes(),
        body.quat_nb[3].to_le_bytes(),
        body.omega_b[0].to_le_bytes(),
        body.omega_b[1].to_le_bytes(),
        body.omega_b[2].to_le_bytes(),
    ];
    let mut record = [0; STATE_RECORD_LEN];
    for (index, field) in fields.into_iter().enumerate() {
        record[index * 8..(index + 1) * 8].copy_from_slice(&field);
    }
    record
}

fn replay(commands: &[u8]) -> Vec<TraceTick> {
    let scenario = Scenario::from_toml(SCENARIO).expect("valid replay scenario");
    let mut simulation = Simulation::free_fall(&scenario).expect("valid initial state");
    let mass = MassProperties::new(1.0, [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]])
        .expect("valid unit mass and inertia");
    let mut history = Vec::new();
    for (input_tick, &force) in commands.iter().enumerate() {
        let wire = encode_command(simulation.clock.tick, force)
            .unwrap_or_else(|error| panic!("input tick {input_tick}, wire: {error:?}"));
        simulation
            .body
            .step(
                &mut simulation.clock,
                &mass,
                Wrench {
                    force_b: [f64::from(force), 0.0, 0.0],
                    torque_b: [0.0; 3],
                },
                [0.0; 3],
            )
            .unwrap_or_else(|error| panic!("input tick {input_tick}: {error:?}"));
        let mut record = [0; TICK_RECORD_LEN];
        record[..STATE_RECORD_LEN].copy_from_slice(&state_record(&simulation));
        record[STATE_RECORD_LEN..].copy_from_slice(&wire);
        history.push(TraceTick {
            tick: simulation.clock.tick,
            record,
        });
    }
    history
}

#[test]
fn late_measurement_change_locates_first_block_and_tick() {
    let commands = [0_u8, 6, 0, 6, 0, 6, 0, 6, 0, 6, 0, 6];
    let baseline = replay(&commands);
    let mut changed = commands;
    changed[10] = 12;
    let candidate = replay(&changed);
    assert_eq!(locate_divergence(&baseline, &baseline), None);
    let mismatch = locate_divergence(&baseline, &candidate).expect("late change must diverge");
    assert_eq!(mismatch.block, 10 / TRACE_BLOCK_TICKS);
    assert_eq!(mismatch.tick, baseline[10].tick);
    assert_eq!(mismatch.tick, 11);
}

#[test]
fn unequal_length_histories_sharing_a_prefix_are_not_identical() {
    let commands = [0_u8, 6, 0, 6, 0, 6, 0, 6, 0, 6, 0, 6];
    let baseline = replay(&commands);
    let prefix = replay(&commands[..8]);
    assert_eq!(&baseline[..8], prefix.as_slice());
    let mismatch = locate_divergence(&baseline, &prefix).expect("length must diverge");
    assert_eq!(mismatch.block, 8 / TRACE_BLOCK_TICKS);
    assert_eq!(mismatch.tick, baseline[8].tick);
    assert_ne!(locate_divergence(&prefix, &baseline), None);
}
