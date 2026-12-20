#![forbid(unsafe_code)]

use sixdof_cli::{CaseManifest, Scenario, Simulation};

const STEP_NS: u64 = 100_000_000;
const START_NS: u64 = 2_000_000_000;
const DURATION_NS: u64 = 8 * STEP_NS;
const BASE_SEED: u64 = 42;

fn scenario() -> Scenario {
    Scenario::from_toml(
        r#"
seed = 42
start_time = { value = 2, unit = "s" }
time_step = { value = 100, unit = "ms" }
sensors = [{ id = "imu", period = { value = 100, unit = "ms" } }]
"#,
    )
    .unwrap()
}

fn fixture() -> Simulation {
    Simulation::free_fall(&scenario()).unwrap()
}

fn manifest(index: u64) -> CaseManifest {
    CaseManifest::new(BASE_SEED, index, DURATION_NS)
}

#[test]
fn fault_matrix_fixture_starts_at_the_known_clock() {
    let simulation = fixture();
    assert_eq!(simulation.clock.tick, 0);
    assert_eq!(simulation.clock.time_ns, START_NS);
    assert_eq!(simulation.clock.dt_ns, STEP_NS);
    assert_eq!(manifest(0).duration_ns, DURATION_NS);
    assert_ne!(manifest(0).seed, manifest(1).seed);
}
