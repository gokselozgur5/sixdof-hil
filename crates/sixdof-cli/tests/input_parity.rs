#![forbid(unsafe_code)]

use sixdof_cli::{ControllerAdapter, Scenario, Simulation};
use sixdof_dynamics::{MassProperties, Wrench};
use sixdof_hil_proto::ack::Ack;

const COMMANDS: [u8; 3] = [0, 6, 0];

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
