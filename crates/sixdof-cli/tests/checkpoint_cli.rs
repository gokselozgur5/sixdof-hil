#![forbid(unsafe_code)]

use sixdof_cli::{at_sensor_boundary, ControllerAdapter, Scenario, Simulation};
use sixdof_dynamics::SimClock;
use sixdof_env::DrydenGust;
use sixdof_sensors::{ideal_pvt, IdealImuSample, ImuWhiteNoise, PvtQueue, PvtSample};

const SCENARIO: &str = r#"
seed = 42
start_time = { value = 2, unit = "s" }
time_step = { value = 50, unit = "ms" }
sensors = [{ id = "imu", period = { value = 100, unit = "ms" } }]
"#;
const DT_NS: u64 = 50_000_000;
const PERIOD_NS: u64 = 100_000_000;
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

    fn sample_boundary(&mut self) -> (IdealImuSample, [f64; 3]) {
        assert!(at_sensor_boundary(
            &self.scenario,
            self.simulation.clock.time_ns
        ));
        let sample = ideal_pvt(&self.simulation.body).expect("finite pvt");
        self.queue
            .push(self.simulation.clock, sample, LATENCY_NS)
            .expect("queue sample");
        self.latency.pending.push(PendingPvt {
            sample,
            measurement_ns: self.simulation.clock.time_ns,
            deadline_ns: self.simulation.clock.time_ns + LATENCY_NS,
        });
        self.latency.last_measurement_ns = Some(self.simulation.clock.time_ns);
        let noise = self.generator.sample(PERIOD_NS).expect("noise sample");
        let gust = self.filter.step(DT_NS).expect("gust step");
        (noise, gust)
    }

    fn advance(&mut self) -> Option<sixdof_sensors::PvtObservation> {
        self.simulation.step().expect("plant step");
        let ready = self.queue.pop_ready(self.simulation.clock);
        if ready.is_some() {
            self.latency.pending.remove(0);
        }
        ready
    }
}

fn restore_queue(snapshot: &LatencySnapshot) -> PvtQueue<4> {
    let mut queue = PvtQueue::new();
    for pending in &snapshot.pending {
        let clock = SimClock {
            tick: 0,
            time_ns: pending.measurement_ns,
            dt_ns: DT_NS,
        };
        queue
            .push(
                clock,
                pending.sample,
                pending.deadline_ns - pending.measurement_ns,
            )
            .expect("restore queued sample");
    }
    queue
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
    let _ = harness.sample_boundary();
    harness.advance();
    let mut restored = restore_queue(&harness.latency);
    assert_eq!(restored.pop_ready(harness.simulation.clock), None);
}
