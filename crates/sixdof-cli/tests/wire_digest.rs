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
