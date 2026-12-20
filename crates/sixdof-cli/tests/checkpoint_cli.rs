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

struct Harness {
    scenario: Scenario,
    simulation: Simulation,
    filter: DrydenGust,
    generator: ImuWhiteNoise,
    queue: PvtQueue<4>,
    latency: LatencySnapshot,
    adapter: ControllerAdapter<u64>,
}

impl Harness {
    fn start() -> Self {
        let scenario = Scenario::from_toml(SCENARIO).expect("valid checkpoint scenario");
        let simulation = Simulation::free_fall(&scenario).expect("valid initial state");
        Self {
            filter: DrydenGust::new(DT_NS, 35.0, [100.0, 80.0, 50.0], [1.0, 0.8, 0.5], 42)
                .expect("valid seeded gust model"),
            generator: ImuWhiteNoise::new(42, [0.01; 3], [0.02; 3]).expect("valid white noise"),
            queue: PvtQueue::new(),
            latency: LatencySnapshot {
                pending: Vec::new(),
                last_measurement_ns: None,
            },
            adapter: ControllerAdapter::new(simulation.clock.tick),
            simulation,
            scenario,
        }
    }
}

#[test]
fn checkpoint_fixture_starts_on_a_sensor_boundary() {
    let mut harness = Harness::start();
    assert_eq!(harness.simulation.clock.time_ns, START_NS);
    assert_eq!(harness.simulation.clock.dt_ns, DT_NS);
    assert!(START_NS.is_multiple_of(100_000_000));
    assert_eq!(LATENCY_NS, 150_000_000);
    assert_eq!(harness.scenario.seed, 42);
    assert_eq!(harness.adapter.pending(), None);
    assert!(harness.latency.pending.is_empty());
    assert_eq!(harness.queue.pop_ready(harness.simulation.clock), None);
    harness.filter.step(DT_NS).expect("gust step");
    harness.generator.sample(DT_NS).expect("noise sample");
}
