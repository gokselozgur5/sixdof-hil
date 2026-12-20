#![forbid(unsafe_code)]

use sixdof_cli::{Scenario, Simulation};
use sixdof_dynamics::{MassProperties, Wrench};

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
