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
