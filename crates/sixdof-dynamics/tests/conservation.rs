use sixdof_dynamics::{MassProperties, RigidBody6Dof, SimClock, Wrench};

const STEPS: u64 = 1_000_000;
const INERTIA: [f64; 3] = [2.0, 3.0, 4.0];
const INITIAL: RigidBody6Dof = RigidBody6Dof {
    pos_ned: [0.0; 3],
    vel_b: [0.0; 3],
    quat_nb: [1.0, 0.0, 0.0, 0.0],
    omega_b: [0.2, 0.3, 0.4],
};
const CLOCK: SimClock = SimClock {
    tick: 0,
    time_ns: 0,
    dt_ns: 1_000_000,
};

fn mass() -> MassProperties {
    let [x, y, z] = INERTIA;
    MassProperties::new(1.0, [[x, 0.0, 0.0], [0.0, y, 0.0], [0.0, 0.0, z]]).unwrap()
}

fn advance(state: &mut RigidBody6Dof, clock: &mut SimClock, mass: &MassProperties) {
    let wrench = Wrench {
        force_b: [0.0; 3],
        torque_b: [0.0; 3],
    };
    let tick = clock.tick + 1;
    state
        .step(clock, mass, wrench, [0.0; 3])
        .unwrap_or_else(|error| panic!("step failed at tick {tick}: {error:?}"));
}

fn ordered_bits(state: RigidBody6Dof) -> [u64; 13] {
    let [n, e, d] = state.pos_ned;
    let [u, v, w] = state.vel_b;
    let [qw, qx, qy, qz] = state.quat_nb;
    let [wx, wy, wz] = state.omega_b;
    [n, e, d, u, v, w, qw, qx, qy, qz, wx, wy, wz].map(f64::to_bits)
}

#[test]
fn torque_free_tumble_conserves_invariants_and_replays_bit_for_bit() {
    let mass = mass();
    let [(mut first, mut first_clock), (mut replay, mut replay_clock)] = [(INITIAL, CLOCK); 2];
    let (initial_energy, initial_momentum) = rotational_invariants(INITIAL);
    let initial_momentum_norm = norm(initial_momentum);
    let limits = [1e-9, 1e-9, 1e-12];
    let mut maxima = [(0.0, 0); 3];
    let mut first_failed = [None; 3];
    let mut first_divergence = None;
    for tick in 1..=STEPS {
        advance(&mut first, &mut first_clock, &mass);
        advance(&mut replay, &mut replay_clock, &mass);
        if ordered_bits(first) != ordered_bits(replay) {
            first_divergence.get_or_insert(tick);
        }

        let (energy, momentum) = rotational_invariants(first);
        let [n, e, d] = momentum;
        let [n0, e0, d0] = initial_momentum;
        let drifts = [
            (energy - initial_energy).abs() / initial_energy,
            norm([n - n0, e - e0, d - d0]) / initial_momentum_norm,
            (norm(first.quat_nb) - 1.0).abs(),
        ];
        for (index, drift) in drifts.into_iter().enumerate() {
            let drift = if drift.is_finite() {
                drift
            } else {
                f64::INFINITY
            };
            if drift > maxima[index].0 {
                maxima[index] = (drift, tick);
            }
            if drift >= limits[index] {
                first_failed[index].get_or_insert(tick);
            }
        }
    }
    let names = ["energy", "inertial momentum", "quaternion norm"];
    for (index, name) in names.into_iter().enumerate() {
        let (maximum, tick) = maxima[index];
        let failure = first_failed[index];
        eprintln!("{name}: max {maximum:.16e} at tick {tick}, first failure {failure:?}");
    }
    eprintln!("First replay divergence tick: {first_divergence:?}");
    assert!(
        first_failed == [None; 3] && first_divergence.is_none(),
        "torque-free conservation or replay failed"
    );
}

fn norm<const N: usize>(vector: [f64; N]) -> f64 {
    vector
        .into_iter()
        .map(|value| value * value)
        .sum::<f64>()
        .sqrt()
}

fn rotational_invariants(state: RigidBody6Dof) -> (f64, [f64; 3]) {
    let [wx, wy, wz] = state.omega_b;
    let [jx, jy, jz] = INERTIA;
    let [hx, hy, hz] = [jx * wx, jy * wy, jz * wz];
    let energy = 0.5 * (wx * hx + wy * hy + wz * hz);

    // Rotate body momentum with the unit quaternion cross-product formula.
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
fn reference_momentum_rotates_into_ned_for_either_quaternion_sign() {
    let half_sqrt = std::f64::consts::FRAC_1_SQRT_2;
    for sign in [-1.0, 1.0] {
        let state = RigidBody6Dof {
            quat_nb: [half_sqrt, 0.0, 0.0, half_sqrt].map(|value| sign * value),
            ..INITIAL
        };
        let (energy, momentum) = rotational_invariants(state);
        let [north, east, down] = momentum;
        assert!((energy - 0.495).abs() < 1e-15);
        assert!(norm([north + 0.9, east - 0.4, down - 1.6]) < 1e-15);
    }
}
