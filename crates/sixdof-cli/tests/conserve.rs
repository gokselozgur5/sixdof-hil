#![forbid(unsafe_code)]

use sixdof_dynamics::RigidBody6Dof;

const INERTIA: [f64; 3] = [2.0, 3.0, 4.0];
const INITIAL: RigidBody6Dof = RigidBody6Dof {
    pos_ned: [0.0; 3],
    vel_b: [0.0; 3],
    quat_nb: [1.0, 0.0, 0.0, 0.0],
    omega_b: [0.2, 0.3, 0.4],
};

fn norm<const N: usize>(vector: [f64; N]) -> f64 {
    vector
        .into_iter()
        .map(|value| value * value)
        .sum::<f64>()
        .sqrt()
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
}
