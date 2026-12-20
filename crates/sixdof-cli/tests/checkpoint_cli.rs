#![forbid(unsafe_code)]

use sixdof_cli::{Scenario, Simulation};

const SCENARIO: &str = r#"
seed = 42
start_time = { value = 2, unit = "s" }
time_step = { value = 50, unit = "ms" }
sensors = [{ id = "imu", period = { value = 100, unit = "ms" } }]
"#;
const START_NS: u64 = 2_000_000_000;

#[test]
fn checkpoint_fixture_starts_on_a_sensor_boundary() {
    let scenario = Scenario::from_toml(SCENARIO).expect("valid checkpoint scenario");
    let simulation = Simulation::free_fall(&scenario).expect("valid initial state");
    assert_eq!(simulation.clock.time_ns, START_NS);
    assert_eq!(simulation.clock.dt_ns, 50_000_000);
    assert!(START_NS.is_multiple_of(100_000_000));
}
