#![forbid(unsafe_code)]

use sixdof_cli::{ControllerAdapter, Scenario, Simulation};
use sixdof_dynamics::{MassProperties, Wrench};
use sixdof_hil_proto::{
    ack::Ack,
    header::{FrameKind, Header},
    wire::HilWireFrame,
};

const COMMANDS: [u8; 3] = [0, 6, 0];

// Version 1 command frames recorded by the replay digest fixture.
const RECORDED_WIRE: [[u8; 17]; 3] = [
    [3, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 5, 156, 58, 246, 246, 0],
    [4, 1, 1, 1, 1, 1, 1, 1, 1, 1, 6, 6, 60, 11, 105, 36, 0],
    [4, 1, 1, 2, 1, 1, 1, 1, 1, 1, 1, 5, 253, 224, 103, 27, 0],
];

const SCENARIO: &str = r#"
seed = 42
start_time = { value = 2, unit = "s" }
time_step = { value = 1, unit = "s" }
sensors = [{ id = "imu", period = { value = 1, unit = "s" } }]
"#;

fn fixture() -> Simulation {
    let scenario = Scenario::from_toml(SCENARIO).expect("valid scenario");
    Simulation::free_fall(&scenario).expect("valid initial state")
}

fn mass() -> MassProperties {
    MassProperties::new(1.0, [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]])
        .expect("valid unit mass and inertia")
}

fn stub(force: u8) -> Wrench {
    Wrench {
        force_b: [f64::from(force), 0.0, 0.0],
        torque_b: [0.0; 3],
    }
}

fn digest(simulation: &Simulation) -> [u8; 128] {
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
    let mut record = [0; 128];
    for (index, field) in fields.into_iter().enumerate() {
        record[index * 8..(index + 1) * 8].copy_from_slice(&field);
    }
    record
}

fn apply(simulation: &mut Simulation, force: u8) {
    simulation
        .body
        .step(&mut simulation.clock, &mass(), stub(force), [0.0; 3])
        .expect("direct stub step");
}

fn replay_direct(commands: [u8; 3]) -> Vec<(u64, [u8; 128])> {
    let mut simulation = fixture();
    let mut adapter = ControllerAdapter::new(simulation.clock.tick);
    let mut samples = Vec::new();
    for force in commands {
        adapter.issue(force).expect("direct command");
        let released = adapter
            .accept(Ack {
                tick: adapter.tick(),
            })
            .expect("matching acknowledgment")
            .expect("released command");
        apply(&mut simulation, released);
        assert_eq!(adapter.tick(), simulation.clock.tick);
        samples.push((simulation.clock.tick, digest(&simulation)));
    }
    samples
}

fn encode_force(tick: u64, force: u8) -> [u8; 17] {
    let frame = HilWireFrame {
        header: Header {
            kind: FrameKind::Command,
            tick,
        },
        payload: &[force],
    };
    let mut scratch = [0; 15];
    let mut wire = [0; 17];
    let len = frame
        .encode_cobs_crc32c(&mut scratch, &mut wire)
        .expect("command frame");
    assert_eq!(len, 17);
    wire
}

fn first_mismatch(left: &[(u64, [u8; 128])], right: &[(u64, [u8; 128])]) -> Option<usize> {
    left.iter()
        .zip(right)
        .position(|(sample, other)| sample != other)
        .or_else(|| (left.len() != right.len()).then_some(left.len().min(right.len())))
}

fn decode_force(wire: &[u8], tick: u64) -> u8 {
    let mut scratch = [0; 32];
    let frame = HilWireFrame::decode_cobs_crc32c(wire, tick, &mut scratch).expect("recorded frame");
    assert_eq!(frame.header.kind, FrameKind::Command);
    frame.payload[0]
}

fn replay_codec(wires: [[u8; 17]; 3]) -> Vec<(u64, [u8; 128])> {
    let mut simulation = fixture();
    let mut adapter = ControllerAdapter::new(simulation.clock.tick);
    let mut samples = Vec::new();
    for wire in wires {
        let force = decode_force(&wire, simulation.clock.tick);
        adapter.issue(force).expect("decoded command");
        let released = adapter
            .accept(Ack {
                tick: adapter.tick(),
            })
            .expect("matching acknowledgment")
            .expect("released command");
        apply(&mut simulation, released);
        assert_eq!(adapter.tick(), simulation.clock.tick);
        samples.push((simulation.clock.tick, digest(&simulation)));
    }
    samples
}

#[test]
fn recorded_scenario_starts_at_the_digest_fixture_clock() {
    let simulation = fixture();
    assert_eq!(COMMANDS, [0, 6, 0]);
    assert_eq!(simulation.clock.tick, 0);
    assert_eq!(simulation.clock.time_ns, 2_000_000_000);
    assert_eq!(stub(6).force_b, [6.0, 0.0, 0.0]);
    let _ = mass();
}

#[test]
fn initial_state_digest_matches_independent_little_endian_bytes() {
    let simulation = fixture();
    let mut expected = [0; 128];
    expected[0..8].copy_from_slice(&0_u64.to_le_bytes());
    expected[8..16].copy_from_slice(&2_000_000_000_u64.to_le_bytes());
    expected[16..24].copy_from_slice(&1_000_000_000_u64.to_le_bytes());
    expected[72..80].copy_from_slice(&1.0_f64.to_le_bytes());
    assert_eq!(digest(&simulation), expected);
}

fn expected_after(step: usize) -> (u64, [u8; 128]) {
    let tick = step as u64 + 1;
    let positions = [0.0_f64, 3.0, 9.0];
    let velocities = [0.0_f64, 6.0, 6.0];
    let mut expected = [0; 128];
    expected[0..8].copy_from_slice(&tick.to_le_bytes());
    expected[8..16].copy_from_slice(&((tick + 2) * 1_000_000_000).to_le_bytes());
    expected[16..24].copy_from_slice(&1_000_000_000_u64.to_le_bytes());
    expected[24..32].copy_from_slice(&positions[step].to_le_bytes());
    expected[48..56].copy_from_slice(&velocities[step].to_le_bytes());
    expected[72..80].copy_from_slice(&1.0_f64.to_le_bytes());
    (tick, expected)
}

#[test]
fn direct_stub_matches_independent_tick_order_and_state_digests() {
    let samples = replay_direct(COMMANDS);
    let expected: Vec<_> = (0..COMMANDS.len()).map(expected_after).collect();
    assert_eq!(samples, expected);
}

#[test]
fn identical_prerecorded_commands_feed_direct_stub_and_record_codec() {
    let expected: Vec<_> = (0..COMMANDS.len()).map(expected_after).collect();
    assert_eq!(replay_direct(COMMANDS), expected);
    assert_eq!(replay_codec(RECORDED_WIRE), expected);
}

#[test]
fn recorded_codec_matches_independent_tick_order_and_state_digests() {
    let samples = replay_codec(RECORDED_WIRE);
    let expected: Vec<_> = (0..COMMANDS.len()).map(expected_after).collect();
    assert_eq!(samples, expected);
}

#[test]
fn matching_tick_order_and_state_digests_keep_the_smallest_mismatch() {
    let direct = replay_direct(COMMANDS);
    let codec = replay_codec(RECORDED_WIRE);
    assert_eq!(
        direct.iter().map(|sample| sample.0).collect::<Vec<_>>(),
        [1, 2, 3]
    );
    assert_eq!(
        codec.iter().map(|sample| sample.0).collect::<Vec<_>>(),
        [1, 2, 3]
    );
    assert_eq!(first_mismatch(&direct, &codec), None);

    let mut changed = RECORDED_WIRE;
    changed[1] = encode_force(1, 12);
    assert_eq!(first_mismatch(&direct, &replay_codec(changed)), Some(1));
    changed[0] = encode_force(0, 12);
    assert_eq!(first_mismatch(&direct, &replay_codec(changed)), Some(0));
}
