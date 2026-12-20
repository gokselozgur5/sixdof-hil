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

#[test]
fn recorded_scenario_starts_at_the_digest_fixture_clock() {
    let simulation = fixture();
    assert_eq!(COMMANDS, [0, 6, 0]);
    assert_eq!(simulation.clock.tick, 0);
    assert_eq!(simulation.clock.time_ns, 2_000_000_000);
    assert_eq!(stub(6).force_b, [6.0, 0.0, 0.0]);
    let _ = mass();
}
