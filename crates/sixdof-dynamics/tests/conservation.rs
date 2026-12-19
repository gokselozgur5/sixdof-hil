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
    state.step(clock, mass, wrench, [0.0; 3]).unwrap();
}

fn ordered_bits(state: RigidBody6Dof) -> [u64; 13] {
    let [n, e, d] = state.pos_ned;
    let [u, v, w] = state.vel_b;
    let [qw, qx, qy, qz] = state.quat_nb;
    let [wx, wy, wz] = state.omega_b;
    [n, e, d, u, v, w, qw, qx, qy, qz, wx, wy, wz].map(f64::to_bits)
}

#[test]
fn torque_free_tumble_replays_bit_for_bit() {
    let mass = mass();
    let [(mut first, mut first_clock), (mut replay, mut replay_clock)] = [(INITIAL, CLOCK); 2];
    for tick in 1..=STEPS {
        advance(&mut first, &mut first_clock, &mass);
        advance(&mut replay, &mut replay_clock, &mass);
        assert_eq!(ordered_bits(first), ordered_bits(replay), "tick {tick}");
    }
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
