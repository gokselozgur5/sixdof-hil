#![forbid(unsafe_code)]

use sixdof_cli::{CaseManifest, Scenario, Simulation};
use sixdof_dynamics::SimClock;
use sixdof_faults::{
    NavigationReplay, ObservationRule, QualityChange, QualityReplay, ReplayGap, ReplayObservation,
    TickInterval,
};
use sixdof_sensors::{PvtObservation, PvtSample};

const STEP_NS: u64 = 100_000_000;
const START_NS: u64 = 2_000_000_000;
const STEPS: u64 = 8;
const DURATION_NS: u64 = STEPS * STEP_NS;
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
}
