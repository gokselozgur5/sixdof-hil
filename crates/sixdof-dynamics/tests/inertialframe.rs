use sixdof_dynamics::{MassProperties, RigidBody6Dof, SimClock, Wrench};

const STEPS: u64 = 2_000;
const INERTIA: [[f64; 3]; 3] = [[4.0, 1.0, 0.5], [1.0, 3.0, 0.25], [0.5, 0.25, 5.0]];
const OMEGA: [f64; 3] = [0.2, -0.3, 0.4];
const IDENTITY: [f64; 4] = [1.0, 0.0, 0.0, 0.0];
const BASIS: [f64; 4] = [0.5, 0.5, 0.5, 0.5];
const INITIAL: RigidBody6Dof = RigidBody6Dof {
    pos_ned: [0.0; 3],
    vel_b: [0.0; 3],
    quat_nb: IDENTITY,
    omega_b: OMEGA,
};
const CLOCK: SimClock = SimClock {
    tick: 0,
    time_ns: 0,
    dt_ns: 1_000_000,
};
const ZERO: Wrench = Wrench {
    force_b: [0.0; 3],
    torque_b: [0.0; 3],
};

fn rotate(quat: [f64; 4], [hx, hy, hz]: [f64; 3]) -> [f64; 3] {
    let [w, x, y, z] = quat;
    let [tx, ty, tz] = [
        2.0 * (y * hz - z * hy),
        2.0 * (z * hx - x * hz),
        2.0 * (x * hy - y * hx),
    ];
    [
        hx + w * tx + y * tz - z * ty,
        hy + w * ty + z * tx - x * tz,
        hz + w * tz + x * ty - y * tx,
    ]
}

fn inertia_mul(inertia: [[f64; 3]; 3], vector: [f64; 3]) -> [f64; 3] {
    inertia.map(|[a, b, c]| a * vector[0] + b * vector[1] + c * vector[2])
}

fn inertial_momentum(quat: [f64; 4], omega: [f64; 3], inertia: [[f64; 3]; 3]) -> [f64; 3] {
    rotate(quat, inertia_mul(inertia, omega))
}

fn inertial_gap(
    left: RigidBody6Dof,
    left_j: [[f64; 3]; 3],
    right: RigidBody6Dof,
    right_j: [[f64; 3]; 3],
) -> f64 {
    let momentum =
        |state: RigidBody6Dof, inertia| inertial_momentum(state.quat_nb, state.omega_b, inertia);
    let rate = |state: RigidBody6Dof| rotate(state.quat_nb, state.omega_b);
    let delta = |a: [f64; 3], b: [f64; 3]| norm(std::array::from_fn(|i| a[i] - b[i]));
    delta(momentum(left, left_j), momentum(right, right_j)).max(delta(rate(left), rate(right)))
}

fn norm(vector: [f64; 3]) -> f64 {
    vector
        .into_iter()
        .map(|value| value * value)
        .sum::<f64>()
        .sqrt()
}

fn advance(state: &mut RigidBody6Dof, clock: &mut SimClock, inertia: [[f64; 3]; 3]) {
    let mass = MassProperties::new(1.0, inertia).unwrap();
    state.step(clock, &mass, ZERO, [0.0; 3]).unwrap();
}

fn conjugate([w, x, y, z]: [f64; 4]) -> [f64; 4] {
    [w, -x, -y, -z]
}

fn transform_spin(omega: [f64; 3]) -> [f64; 3] {
    rotate(conjugate(BASIS), omega)
}

fn transform_inertia(inertia: [[f64; 3]; 3]) -> [[f64; 3]; 3] {
    let axes = [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]];
    let columns =
        axes.map(|axis| rotate(conjugate(BASIS), inertia_mul(inertia, rotate(BASIS, axis))));
    std::array::from_fn(|i| std::array::from_fn(|j| columns[j][i]))
}

#[test]
fn identity_attitude_keeps_body_momentum_in_ned() {
    let body = inertia_mul(INERTIA, OMEGA);
    assert_eq!(body, [0.7, -0.6, 2.025]);
    assert_eq!(inertial_momentum(IDENTITY, OMEGA, INERTIA), body);
}

#[test]
fn torque_free_tumble_conserves_independent_inertial_momentum() {
    let (mut state, mut clock) = (INITIAL, CLOCK);
    let initial = inertial_momentum(IDENTITY, OMEGA, INERTIA);
    let mut first_failed = None;
    for tick in 1..=STEPS {
        advance(&mut state, &mut clock, INERTIA);
        let momentum = inertial_momentum(state.quat_nb, state.omega_b, INERTIA);
        let drift = norm(std::array::from_fn(|i| momentum[i] - initial[i])) / norm(initial);
        if drift >= 1e-9 {
            first_failed.get_or_insert((tick, drift, state.omega_b));
        }
    }
    assert_eq!(first_failed, None, "first failing input {first_failed:?}");
}

#[test]
fn transformed_basis_matches_initial_inertial_momentum() {
    let inertia = transform_inertia(INERTIA);
    let omega = transform_spin(OMEGA);
    let original = inertial_momentum(IDENTITY, OMEGA, INERTIA);
    let mapped = inertial_momentum(BASIS, omega, inertia);
    let gap = norm(std::array::from_fn(|i| mapped[i] - original[i]));
    assert!(gap < 1e-12, "first failing input BASIS gap {gap}");
    assert_ne!(inertia, INERTIA);
}

#[test]
fn transformed_basis_matches_the_original_inertial_trajectory() {
    let inertia = transform_inertia(INERTIA);
    let (mut original, mut original_clock) = (INITIAL, CLOCK);
    let mut mapped = RigidBody6Dof {
        quat_nb: BASIS,
        omega_b: transform_spin(OMEGA),
        ..INITIAL
    };
    let mut mapped_clock = CLOCK;
    let mut first_failed = None;
    for tick in 1..=STEPS {
        advance(&mut original, &mut original_clock, INERTIA);
        advance(&mut mapped, &mut mapped_clock, inertia);
        let gap = inertial_gap(original, INERTIA, mapped, inertia);
        if gap >= 1e-9 {
            first_failed.get_or_insert((tick, gap, original.omega_b, mapped.omega_b));
        }
    }
    assert_eq!(first_failed, None, "first failing input {first_failed:?}");
}

#[test]
fn untransformed_inertia_breaks_inertial_equivalence() {
    let (mut original, mut original_clock) = (INITIAL, CLOCK);
    let mut wrong = RigidBody6Dof {
        quat_nb: BASIS,
        omega_b: transform_spin(OMEGA),
        ..INITIAL
    };
    let mut wrong_clock = CLOCK;
    let original_norm = norm(inertial_momentum(IDENTITY, OMEGA, INERTIA));
    let wrong_norm = norm(inertial_momentum(BASIS, wrong.omega_b, INERTIA));
    let mut first_gap = inertial_gap(original, INERTIA, wrong, INERTIA);
    let mut first_tick = 0;
    let mut max_norm_drift = 0.0_f64;
    for tick in 1..=STEPS {
        advance(&mut original, &mut original_clock, INERTIA);
        advance(&mut wrong, &mut wrong_clock, INERTIA);
        let gap = inertial_gap(original, INERTIA, wrong, INERTIA);
        if first_gap < 1e-3 && gap >= 1e-3 {
            first_gap = gap;
            first_tick = tick;
        }
        let original_drift = (norm(inertial_momentum(
            original.quat_nb,
            original.omega_b,
            INERTIA,
        )) - original_norm)
            .abs()
            / original_norm;
        let wrong_drift =
            (norm(inertial_momentum(wrong.quat_nb, wrong.omega_b, INERTIA)) - wrong_norm).abs()
                / wrong_norm;
        max_norm_drift = max_norm_drift.max(original_drift).max(wrong_drift);
    }
    assert!(
        first_gap >= 1e-3,
        "first failing input tick {first_tick} gap {first_gap}"
    );
    assert!(
        max_norm_drift < 1e-9,
        "momentum norm drifted by {max_norm_drift}"
    );
}
