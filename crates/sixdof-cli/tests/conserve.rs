#![forbid(unsafe_code)]

use sixdof_cli::Scenario;
use sixdof_dynamics::{MassProperties, RigidBody6Dof, SimClock, Wrench};

const INERTIA: [f64; 3] = [2.0, 3.0, 4.0];
const INITIAL: RigidBody6Dof = RigidBody6Dof {
    pos_ned: [0.0; 3],
    vel_b: [0.0; 3],
    quat_nb: [1.0, 0.0, 0.0, 0.0],
    omega_b: [0.2, 0.3, 0.4],
};

const SCENARIO: &str = r#"
seed = 42
start_time = { value = 0, unit = "s" }
time_step = { value = 1, unit = "ms" }
sensors = [{ id = "imu", period = { value = 1, unit = "ms" } }]
"#;

fn mass() -> MassProperties {
    let [x, y, z] = INERTIA;
    MassProperties::new(1.0, [[x, 0.0, 0.0], [0.0, y, 0.0], [0.0, 0.0, z]]).unwrap()
}

fn record_tumble(steps: u64) -> (Vec<(u64, RigidBody6Dof)>, SimClock) {
    let scenario = Scenario::from_toml(SCENARIO).unwrap();
    let mass = mass();
    let mut body = INITIAL;
    let mut clock = scenario.clock;
    let mut samples = vec![(clock.tick, body)];
    let wrench = Wrench {
        force_b: [0.0; 3],
        torque_b: [0.0; 3],
    };
    for _ in 0..steps {
        body.step(&mut clock, &mass, wrench, [0.0; 3]).unwrap();
        samples.push((clock.tick, body));
    }
    (samples, clock)
}

fn norm<const N: usize>(vector: [f64; N]) -> f64 {
    vector
        .into_iter()
        .map(|value| value * value)
        .sum::<f64>()
        .sqrt()
}

#[derive(Clone, Copy, Debug)]
struct Certificate {
    seed: u64,
    duration_ns: u64,
    model: &'static str,
    initial_energy_drift: f64,
    initial_momentum_drift: f64,
    worst_energy_drift: f64,
    worst_momentum_drift: f64,
    quaternion_norm_deviation: f64,
    worst_tick: u64,
    first_failing_tick: Option<u64>,
}

fn certify(seed: u64, duration_ns: u64, samples: &[(u64, RigidBody6Dof)]) -> Certificate {
    let initial = samples[0].1;
    let start = relative_drifts(initial, initial);
    let mut worst = start;
    let mut worst_tick = samples[0].0;
    let mut first_failing_tick = None;
    let limits = [1e-9, 1e-9, 1e-12];
    for &(tick, state) in samples {
        let mut drifts = relative_drifts(initial, state);
        for drift in &mut drifts {
            if !drift.is_finite() {
                *drift = f64::INFINITY;
            }
        }
        for index in 0..3 {
            if drifts[index] > worst[index] {
                worst[index] = drifts[index];
                worst_tick = tick;
            }
            if drifts[index] >= limits[index] {
                first_failing_tick.get_or_insert(tick);
            }
        }
    }
    Certificate {
        seed,
        duration_ns,
        model: "diag(2,3,4)-torque-free",
        initial_energy_drift: start[0],
        initial_momentum_drift: start[1],
        worst_energy_drift: worst[0],
        worst_momentum_drift: worst[1],
        quaternion_norm_deviation: worst[2],
        worst_tick,
        first_failing_tick,
    }
}

fn failure_report(certificate: &Certificate) -> Option<String> {
    certificate.first_failing_tick.map(|tick| {
        format!(
            "seed={} duration_ns={} model={} worst_tick={} first_failing_tick={tick}",
            certificate.seed, certificate.duration_ns, certificate.model, certificate.worst_tick
        )
    })
}

fn relative_drifts(initial: RigidBody6Dof, state: RigidBody6Dof) -> [f64; 3] {
    let (energy0, momentum0) = rotational_invariants(initial);
    let (energy, momentum) = rotational_invariants(state);
    let momentum_delta = [
        momentum[0] - momentum0[0],
        momentum[1] - momentum0[1],
        momentum[2] - momentum0[2],
    ];
    [
        (energy - energy0).abs() / energy0,
        norm(momentum_delta) / norm(momentum0),
        (norm(state.quat_nb) - 1.0).abs(),
    ]
}

fn rotational_invariants(state: RigidBody6Dof) -> (f64, [f64; 3]) {
    let [wx, wy, wz] = state.omega_b;
    let [jx, jy, jz] = INERTIA;
    let [hx, hy, hz] = [jx * wx, jy * wy, jz * wz];
    let energy = 0.5 * (wx * hx + wy * hy + wz * hz);
    let [w, x, y, z] = state.quat_nb;
    let [tx, ty, tz] = [
        2.0 * (y * hz - z * hy),
        2.0 * (z * hx - x * hz),
        2.0 * (x * hy - y * hx),
    ];
    let momentum = [
        hx + w * tx + y * tz - z * ty,
        hy + w * ty + z * tx - x * tz,
        hz + w * tz + x * ty - y * tx,
    ];
    (energy, momentum)
}

#[test]
fn independent_invariants_match_the_hand_computed_tumble_start() {
    let (energy, momentum) = rotational_invariants(INITIAL);
    assert!((energy - 0.495).abs() < 1e-15);
    assert!(norm([momentum[0] - 0.4, momentum[1] - 0.9, momentum[2] - 1.6]) < 1e-15);
    assert!((norm(INITIAL.quat_nb) - 1.0).abs() < 1e-15);
}

#[test]
fn initial_sample_reports_zero_energy_momentum_and_quaternion_drift() {
    let drifts = relative_drifts(INITIAL, INITIAL);
    assert_eq!(drifts, [0.0, 0.0, 0.0]);
    let certificate = certify(42, 1_000_000, &[(0, INITIAL), (1, INITIAL)]);
    assert_eq!((certificate.seed, certificate.duration_ns), (42, 1_000_000));
    assert_eq!(certificate.model, "diag(2,3,4)-torque-free");
    assert_eq!(certificate.initial_energy_drift, 0.0);
    assert_eq!(certificate.initial_momentum_drift, 0.0);
    assert_eq!(certificate.worst_energy_drift, 0.0);
    assert_eq!(certificate.worst_momentum_drift, 0.0);
    assert_eq!(certificate.quaternion_norm_deviation, 0.0);
}

#[test]
fn short_torque_free_run_records_seed_duration_and_model() {
    let scenario = Scenario::from_toml(SCENARIO).unwrap();
    let (samples, _) = record_tumble(8);
    let duration_ns = 8 * scenario.clock.dt_ns;
    let certificate = certify(scenario.seed, duration_ns, &samples);
    assert_eq!(samples[0].1, INITIAL);
    assert_eq!(certificate.seed, 42);
    assert_eq!(certificate.duration_ns, 8_000_000);
    assert_eq!(certificate.model, "diag(2,3,4)-torque-free");
    assert!(certificate.worst_energy_drift < 1e-9);
    assert_eq!(certificate.first_failing_tick, None);
    assert_eq!(failure_report(&certificate), None);
}

#[test]
fn reference_run_reports_drifts_within_specified_thresholds() {
    let scenario = Scenario::from_toml(SCENARIO).unwrap();
    let (samples, clock) = record_tumble(1_000_000);
    let duration_ns = 1_000_000 * scenario.clock.dt_ns;
    let certificate = certify(scenario.seed, duration_ns, &samples);
    assert_eq!(certificate.seed, scenario.seed);
    assert_eq!(samples.len(), 1_000_001);
    assert_eq!(clock.tick, 1_000_000);
    assert_eq!(clock.time_ns, 1_000_000_000_000);
    eprintln!(
        "seed={} duration_ns={} model={} initial_energy={:.16e} worst_energy={:.16e} initial_momentum={:.16e} worst_momentum={:.16e} quaternion={:.16e} worst_tick={}",
        certificate.seed,
        certificate.duration_ns,
        certificate.model,
        certificate.initial_energy_drift,
        certificate.worst_energy_drift,
        certificate.initial_momentum_drift,
        certificate.worst_momentum_drift,
        certificate.quaternion_norm_deviation,
        certificate.worst_tick
    );
    assert_eq!(certificate.initial_energy_drift, 0.0);
    assert_eq!(certificate.initial_momentum_drift, 0.0);
    assert!(certificate.worst_energy_drift < 1e-9);
    assert!(certificate.worst_momentum_drift < 1e-9);
    assert!(certificate.quaternion_norm_deviation < 1e-12);
    assert_eq!(certificate.first_failing_tick, None);
    assert_eq!(certificate.duration_ns, 1_000_000_000_000);
}

#[test]
fn threshold_breach_reports_seed_duration_model_and_worst_tick() {
    let mut drifted = INITIAL;
    drifted.omega_b[0] = 0.3;
    let samples = [(0, INITIAL), (1, INITIAL), (4, drifted)];
    let certificate = certify(42, 4_000_000, &samples);
    let report = failure_report(&certificate).expect("threshold breach");
    assert_eq!(certificate.first_failing_tick, Some(4));
    assert_eq!(certificate.worst_tick, 4);
    assert!(certificate.worst_energy_drift >= 1e-9);
    assert!(report.contains("seed=42"));
    assert!(report.contains("duration_ns=4000000"));
    assert!(report.contains("model=diag(2,3,4)-torque-free"));
    assert!(report.contains("worst_tick=4"));
    assert!(report.contains("first_failing_tick=4"));
}
