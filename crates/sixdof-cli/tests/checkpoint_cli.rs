#![forbid(unsafe_code)]

use sixdof_cli::{
    at_sensor_boundary, restore_checkpoint, save_checkpoint, CheckpointError, ControllerAdapter,
    Scenario, ScenarioCheckpoint, Simulation, SimulationSnapshot, CHECKPOINT_MODEL_REVISION,
};
use sixdof_dynamics::{SimClock, SimError};
use sixdof_env::DrydenGust;
use sixdof_hil_proto::crc::crc32c;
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

fn observe_bytes(noise: IdealImuSample, gust: [f64; 3], delivered: Option<PvtSample>) -> Vec<u8> {
    let mut bytes = Vec::new();
    for value in noise
        .angular_rate_b
        .into_iter()
        .chain(noise.specific_force_b)
        .chain(gust)
    {
        bytes.extend_from_slice(&value.to_le_bytes());
    }
    if let Some(sample) = delivered {
        for value in sample.position_ned.into_iter().chain(sample.velocity_ned) {
            bytes.extend_from_slice(&value.to_le_bytes());
        }
    }
    bytes
}

fn continue_run(harness: &mut Harness, steps: u64) -> (Vec<Vec<u8>>, u32) {
    let mut observations = Vec::new();
    let mut digest_bytes = Vec::new();
    for _ in 0..steps {
        if let Some(observation) = harness.advance() {
            let chunk = observe_bytes(
                IdealImuSample {
                    angular_rate_b: [0.0; 3],
                    specific_force_b: [0.0; 3],
                },
                [0.0; 3],
                Some(observation.sample),
            );
            digest_bytes.extend_from_slice(&chunk);
            observations.push(chunk);
        }
        if at_sensor_boundary(&harness.scenario, harness.simulation.clock.time_ns) {
            let (noise, gust) = harness.sample_boundary();
            let chunk = observe_bytes(noise, gust, None);
            digest_bytes.extend_from_slice(&chunk);
            observations.push(chunk);
        }
    }
    (observations, crc32c(&digest_bytes))
}

fn harness_from_checkpoint(
    checkpoint: ScenarioCheckpoint<DrydenGust, LatencySnapshot, ImuWhiteNoise, u64>,
) -> Harness {
    let restored = restore_checkpoint(checkpoint).expect("compatible revision");
    Harness {
        scenario: Scenario::from_toml(SCENARIO).expect("valid checkpoint scenario"),
        queue: restore_queue(&restored.latency),
        simulation: restored.simulation,
        filter: restored.filter,
        generator: restored.generator,
        latency: restored.latency,
        adapter: restored.adapter,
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
    let _ = harness.sample_boundary();
    harness.advance();
    let mut restored = restore_queue(&harness.latency);
    assert_eq!(restored.pop_ready(harness.simulation.clock), None);
}

#[test]
fn saved_checkpoint_keeps_filter_queue_generator_and_pending_exchange() {
    let mut harness = Harness::start();
    let (noise, gust) = harness.sample_boundary();
    harness.adapter.issue(10).expect("queue command");
    let checkpoint = save_checkpoint(
        &harness.scenario,
        &harness.simulation,
        harness.filter.clone(),
        harness.latency.clone(),
        harness.generator.clone(),
        &harness.adapter,
    )
    .expect("save at sensor boundary");
    assert_eq!(checkpoint.exchange.pending, Some(10));
    assert_eq!(checkpoint.latency.pending.len(), 1);
    assert_eq!(checkpoint.latency.last_measurement_ns, Some(START_NS));
    let restored = restore_checkpoint(checkpoint).expect("compatible revision");
    assert_eq!(restored.adapter.pending(), Some(&10));
    let bytes = observe_bytes(noise, gust, None);
    assert_ne!(crc32c(&bytes), 0);
    let _ = continue_run(&mut harness, 1);
}

#[test]
fn restored_checkpoint_recovers_next_observations_and_digest() {
    let mut baseline = Harness::start();
    baseline.sample_boundary();
    baseline.adapter.issue(10).expect("queue command");
    let checkpoint = save_checkpoint(
        &baseline.scenario,
        &baseline.simulation,
        baseline.filter.clone(),
        baseline.latency.clone(),
        baseline.generator.clone(),
        &baseline.adapter,
    )
    .expect("save at sensor boundary");
    let expected = continue_run(&mut baseline, 6);
    let mut restored = harness_from_checkpoint(checkpoint);
    assert_eq!(restored.adapter.pending(), Some(&10));
    assert_eq!(continue_run(&mut restored, 6), expected);
    assert_eq!(restored.simulation.clock, baseline.simulation.clock);
}

#[test]
fn incompatible_model_revision_is_refused_without_restore() {
    let mut harness = Harness::start();
    harness.sample_boundary();
    harness.adapter.issue(10).expect("queue command");
    let mut checkpoint = save_checkpoint(
        &harness.scenario,
        &harness.simulation,
        harness.filter.clone(),
        harness.latency.clone(),
        harness.generator.clone(),
        &harness.adapter,
    )
    .expect("save at sensor boundary");
    checkpoint.model_revision = CHECKPOINT_MODEL_REVISION + 1;
    assert_eq!(
        restore_checkpoint(checkpoint).err(),
        Some(CheckpointError::IncompatibleModelRevision {
            expected: CHECKPOINT_MODEL_REVISION,
            found: CHECKPOINT_MODEL_REVISION + 1,
        })
    );
    assert_eq!(harness.adapter.pending(), Some(&10));
    assert_eq!(harness.simulation.clock.time_ns, START_NS);
}

type Fault = fn(&mut SimulationSnapshot);

#[test]
fn restore_refuses_a_body_or_clock_that_cannot_be_resumed() {
    let mut harness = Harness::start();
    harness.sample_boundary();
    harness.adapter.issue(10).expect("queue command");
    let checkpoint = save_checkpoint(
        &harness.scenario,
        &harness.simulation,
        harness.filter.clone(),
        harness.latency.clone(),
        harness.generator.clone(),
        &harness.adapter,
    )
    .expect("save at sensor boundary");
    let rows: [(Fault, SimError); 4] = [
        (|s| s.body.pos_ned[0] = f64::NAN, SimError::NonFiniteState),
        (|s| s.clock.dt_ns = 0, SimError::InvalidStepSize),
        (
            |s| (s.clock.tick, s.clock.time_ns) = (1, 0),
            SimError::OutOfOrderTick,
        ),
        (
            |s| s.body.quat_nb = [0.0; 4],
            SimError::QuaternionDegenerate,
        ),
    ];
    for (fault, expected) in rows {
        let mut changed = checkpoint.clone();
        fault(&mut changed.simulation);
        assert_eq!(
            restore_checkpoint(changed).err(),
            Some(CheckpointError::Dynamics(expected))
        );
    }
}
