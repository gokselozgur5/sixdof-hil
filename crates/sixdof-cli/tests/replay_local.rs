#![forbid(unsafe_code)]

use sixdof_cli::{ControllerAdapter, Scenario, Simulation};

const STEP_NS: u64 = 100_000_000;
const START_NS: u64 = 2_000_000_000;
const INPUTS: [u64; 3] = [10, 20, 30];
const DURATION_NS: u64 = 3 * STEP_NS;

fn fixture() -> Simulation {
    let scenario = Scenario::from_toml(
        r#"
seed = 42
start_time = { value = 2, unit = "s" }
time_step = { value = 100, unit = "ms" }
sensors = [{ id = "imu", period = { value = 100, unit = "ms" } }]
"#,
    )
    .unwrap();
    Simulation::free_fall(&scenario).unwrap()
}

#[test]
fn local_replay_fixture_starts_at_the_known_clock() {
    let simulation = fixture();
    assert_eq!(INPUTS, [10, 20, 30]);
    assert_eq!(simulation.clock.tick, 0);
    assert_eq!(simulation.clock.time_ns, START_NS);
    assert_eq!(simulation.clock.dt_ns, STEP_NS);
    let adapter = ControllerAdapter::<u64>::new(simulation.clock.tick);
    assert_eq!(adapter.tick(), 0);
}
