#![forbid(unsafe_code)]

use sixdof_cli::{
    record_local, replay_local, CaseManifest, ControllerAdapter, ReplayError, ReplayFailure,
    Scenario, Simulation,
};
use sixdof_dynamics::SimClock;
use sixdof_faults::{
    NavigationReplay, ObservationRule, QualityChange, QualityReplay, ReplayGap, ReplayObservation,
    TickInterval,
};
use sixdof_hil_proto::ack::Ack;
use sixdof_sensors::{PvtObservation, PvtSample};

const STEP_NS: u64 = 100_000_000;
const START_NS: u64 = 2_000_000_000;
const STEPS: u64 = 8;
const DURATION_NS: u64 = STEPS * STEP_NS;
const BASE_SEED: u64 = 42;
const QUALITY_FLOOR: f64 = 30.0;
const FAIL_TICK: u64 = 2;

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

fn recording() -> [PvtObservation; 8] {
    std::array::from_fn(|index| PvtObservation {
        sample: PvtSample {
            position_ned: [index as f64, 2.0, -3.0],
            velocity_ned: [-0.0, index as f64, 4.0],
        },
        measurement_ns: START_NS + STEP_NS * index as u64,
        deadline_ns: START_NS + STEP_NS * index as u64 + 1,
        delivery_ns: START_NS + STEP_NS * (index as u64 + 1),
    })
}

fn manifest(index: u64) -> CaseManifest {
    CaseManifest::new(BASE_SEED, index, DURATION_NS)
}

fn clock_at(tick: u64) -> SimClock {
    SimClock {
        tick,
        time_ns: START_NS + tick * STEP_NS,
        dt_ns: STEP_NS,
    }
}

#[derive(Clone, Copy)]
struct FaultCase {
    dropout: bool,
    degraded: bool,
}

const MATRIX: [FaultCase; 4] = [
    FaultCase {
        dropout: false,
        degraded: false,
    },
    FaultCase {
        dropout: true,
        degraded: false,
    },
    FaultCase {
        dropout: false,
        degraded: true,
    },
    FaultCase {
        dropout: true,
        degraded: true,
    },
];

fn quality_series(degraded: bool) -> Vec<QualityChange> {
    if degraded {
        vec![
            QualityChange {
                tick: 0,
                quality: 45.0,
            },
            QualityChange {
                tick: 2,
                quality: 28.0,
            },
            QualityChange {
                tick: 6,
                quality: 45.0,
            },
        ]
    } else {
        vec![QualityChange {
            tick: 0,
            quality: 45.0,
        }]
    }
}

fn dropout_rules(dropout: bool) -> Vec<ObservationRule<ReplayGap>> {
    if dropout {
        vec![ObservationRule {
            interval: TickInterval::new(3, 6).unwrap(),
            replacement: ReplayGap::Unavailable,
        }]
    } else {
        Vec::new()
    }
}

fn reference_command(tick: u64, observation: ReplayObservation, quality: Option<f64>) -> u64 {
    match observation {
        ReplayObservation::Unavailable => 0,
        ReplayObservation::Stale(_) | ReplayObservation::Fresh(_) => {
            if quality.is_some_and(|value| value < QUALITY_FLOOR) {
                1
            } else {
                10 + tick
            }
        }
    }
}

fn expected_commands(case: FaultCase) -> Vec<u64> {
    let source = recording();
    let changes = quality_series(case.degraded);
    let quality = QualityReplay::new(&changes).unwrap();
    let rules = dropout_rules(case.dropout);
    let mut navigation = NavigationReplay::new(&rules);
    (0..STEPS)
        .map(|tick| {
            let observed = navigation
                .observe(clock_at(tick), Some(&source[tick as usize]))
                .unwrap();
            reference_command(tick, observed, quality.quality_at(clock_at(tick)))
        })
        .collect()
}

fn live_commands(case: FaultCase) -> (Vec<u64>, Simulation, u64) {
    let source = recording();
    let changes = quality_series(case.degraded);
    let quality = QualityReplay::new(&changes).unwrap();
    let rules = dropout_rules(case.dropout);
    let mut navigation = NavigationReplay::new(&rules);
    let mut simulation = fixture();
    let mut adapter = ControllerAdapter::new(simulation.clock.tick);
    let transcript = record_local(
        &mut simulation,
        &mut adapter,
        DURATION_NS,
        |tick| {
            let observed = navigation
                .observe(clock_at(tick), Some(&source[tick as usize]))
                .unwrap();
            reference_command(tick, observed, quality.quality_at(clock_at(tick)))
        },
        |tick| Some(Ack { tick }),
    )
    .unwrap();
    let commands = transcript
        .records()
        .iter()
        .map(|record| record.input)
        .collect::<Vec<_>>();
    let mut replayed = fixture();
    let mut replay_adapter = ControllerAdapter::new(replayed.clock.tick);
    replay_local(&mut replayed, &mut replay_adapter, DURATION_NS, &transcript).unwrap();
    assert_eq!(replayed.clock, simulation.clock);
    (commands, replayed, replay_adapter.responses())
}

fn first_mismatch(actual: &[u64], expected: &[u64]) -> Option<usize> {
    actual
        .iter()
        .zip(expected)
        .position(|(left, right)| left != right)
        .or_else(|| (actual.len() != expected.len()).then_some(actual.len().min(expected.len())))
}

#[derive(Clone, Debug, PartialEq, Eq)]
struct ScenarioStatus {
    index: u64,
    seed: u64,
    ticks: u64,
    commands: Vec<u64>,
    failed_tick: Option<u64>,
}

fn successful_status(index: u64, case: FaultCase) -> ScenarioStatus {
    let case_manifest = manifest(index);
    let expected = expected_commands(case);
    let (commands, simulation, responses) = live_commands(case);
    assert_eq!(
        first_mismatch(&commands, &expected),
        None,
        "case {index} seed {}",
        case_manifest.seed
    );
    assert_eq!(simulation.clock.tick, STEPS);
    assert_eq!(responses, STEPS);
    ScenarioStatus {
        index,
        seed: case_manifest.seed,
        ticks: simulation.clock.tick,
        commands,
        failed_tick: None,
    }
}

fn matrix_summary() -> Vec<ScenarioStatus> {
    MATRIX
        .iter()
        .copied()
        .enumerate()
        .map(|(index, case)| successful_status(index as u64, case))
        .collect()
}

fn timeout_error() -> ReplayError {
    let mut simulation = fixture();
    let mut adapter = ControllerAdapter::new(simulation.clock.tick);
    record_local(
        &mut simulation,
        &mut adapter,
        DURATION_NS,
        |tick| 10 + tick,
        |tick| (tick != FAIL_TICK).then_some(Ack { tick }),
    )
    .unwrap_err()
}

#[test]
fn fault_matrix_fixture_starts_at_the_known_clock() {
    let simulation = fixture();
    assert_eq!(simulation.clock.tick, 0);
    assert_eq!(simulation.clock.time_ns, START_NS);
    assert_eq!(simulation.clock.dt_ns, STEP_NS);
    assert_eq!(manifest(0).duration_ns, DURATION_NS);
    assert_ne!(manifest(0).seed, manifest(1).seed);
    assert_eq!(recording()[0].sample.position_ned, [0.0, 2.0, -3.0]);
    assert_eq!(clock_at(0).time_ns, START_NS);
    assert_eq!(MATRIX.len(), 4);
    assert!(MATRIX[3].dropout && MATRIX[3].degraded);
    let degraded = quality_series(true);
    let quality = QualityReplay::new(&degraded).unwrap();
    assert_eq!(quality.quality_at(clock_at(2)), Some(28.0));
    let rules = dropout_rules(true);
    let mut navigation = NavigationReplay::new(&rules);
    let source = recording();
    assert_eq!(
        navigation.observe(clock_at(3), Some(&source[3])).unwrap(),
        ReplayObservation::Unavailable
    );
    assert_eq!(expected_commands(MATRIX[1])[3], 0);
    assert_eq!(expected_commands(MATRIX[2])[2], 1);
    let (commands, simulation, responses) = live_commands(MATRIX[3]);
    assert_eq!(commands, expected_commands(MATRIX[3]));
    assert_eq!(simulation.clock.tick, STEPS);
    assert_eq!(responses, STEPS);
    assert_eq!(
        first_mismatch(&commands, &expected_commands(MATRIX[3])),
        None
    );
    let mut changed = expected_commands(MATRIX[0]);
    changed[5] = 99;
    assert_eq!(
        first_mismatch(&live_commands(MATRIX[0]).0, &changed),
        Some(5)
    );
    changed[0] = 99;
    assert_eq!(
        first_mismatch(&live_commands(MATRIX[0]).0, &changed),
        Some(0)
    );
    assert_eq!(matrix_summary().len(), MATRIX.len());
}

#[test]
fn offline_reference_controller_replays_seeded_fault_fixtures() {
    let simulation = fixture();
    assert_eq!(simulation.clock.tick, 0);
    assert_eq!(manifest(0).duration_ns, DURATION_NS);
    let summary = matrix_summary();
    assert_eq!(summary.len(), MATRIX.len());
    for (index, status) in summary.iter().enumerate() {
        assert_eq!(status.index, index as u64);
        assert_eq!(status.seed, manifest(index as u64).seed);
        assert_eq!(status.ticks, STEPS);
        assert_eq!(status.failed_tick, None);
        assert_eq!(status.commands, expected_commands(MATRIX[index]));
    }
    assert_eq!(summary[1].commands[3], 0);
    assert_eq!(summary[2].commands[2], 1);
    assert_eq!(summary[3].commands[3], 0);
    let mut changed = expected_commands(MATRIX[0]);
    changed[5] = 99;
    assert_eq!(first_mismatch(&summary[0].commands, &changed), Some(5));
    changed[0] = 99;
    assert_eq!(first_mismatch(&summary[0].commands, &changed), Some(0));
}

#[test]
fn matrix_runs_are_bounded_reproducible_and_record_the_failing_scenario() {
    let first = matrix_summary();
    let second = matrix_summary();
    assert_eq!(first, second);
    for status in &first {
        assert!(status.ticks <= STEPS);
        assert_eq!(status.ticks, STEPS);
    }

    let error = timeout_error();
    assert_eq!(error.last_completed_tick, FAIL_TICK);
    assert!(matches!(
        error.failure,
        ReplayFailure::Adapter(adapter) if adapter.failure == sixdof_cli::AdapterFailure::Timeout
    ));
    let failing = ScenarioStatus {
        index: 4,
        seed: manifest(4).seed,
        ticks: error.last_completed_tick,
        commands: Vec::new(),
        failed_tick: Some(error.last_completed_tick),
    };
    let mut recorded = first;
    recorded.push(failing.clone());
    let reported = recorded
        .iter()
        .find(|status| status.failed_tick.is_some())
        .cloned();
    assert_eq!(reported, Some(failing));
    assert_eq!(reported.unwrap().seed, manifest(4).seed);
}
