#![forbid(unsafe_code)]

use sixdof_cli::{ControllerAdapter, Scenario, Simulation};
use sixdof_env::DrydenGust;
use sixdof_sensors::{ImuWhiteNoise, PvtQueue, PvtSample};

const SCENARIO: &str = r#"
seed = 42
start_time = { value = 2, unit = "s" }
time_step = { value = 50, unit = "ms" }
sensors = [{ id = "imu", period = { value = 100, unit = "ms" } }]
"#;
const DT_NS: u64 = 50_000_000;
const LATENCY_NS: u64 = 150_000_000;
const START_NS: u64 = 2_000_000_000;

#[derive(Clone, Debug, PartialEq)]
struct PendingPvt {
    sample: PvtSample,
    measurement_ns: u64,
    deadline_ns: u64,
}

#[derive(Clone, Debug, PartialEq)]
struct LatencySnapshot {
    pending: Vec<PendingPvt>,
    last_measurement_ns: Option<u64>,
}

#[test]
fn checkpoint_fixture_starts_on_a_sensor_boundary() {
    let scenario = Scenario::from_toml(SCENARIO).expect("valid checkpoint scenario");
    let simulation = Simulation::free_fall(&scenario).expect("valid initial state");
    assert_eq!(simulation.clock.time_ns, START_NS);
    assert_eq!(simulation.clock.dt_ns, 50_000_000);
    assert!(START_NS.is_multiple_of(100_000_000));
}
