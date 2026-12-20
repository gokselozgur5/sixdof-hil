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
