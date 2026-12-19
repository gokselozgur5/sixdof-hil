use sixdof_dynamics::{MassProperties, RigidBody6Dof, SimClock, Wrench};

const REST: RigidBody6Dof = RigidBody6Dof {
    pos_ned: [0.0; 3],
    vel_b: [0.0; 3],
    quat_nb: [1.0, 0.0, 0.0, 0.0],
    omega_b: [0.0; 3],
};
const ZERO_WRENCH: Wrench = Wrench {
    force_b: [0.0; 3],
    torque_b: [0.0; 3],
};
const CLOCK: SimClock = SimClock {
    tick: 0,
    time_ns: 0,
    dt_ns: 10_000_000,
};

fn mass() -> MassProperties {
    MassProperties::new(2.0, [[2.0, 0.0, 0.0], [0.0, 3.0, 0.0], [0.0, 0.0, 4.0]]).unwrap()
}

fn assert_close(actual: f64, expected: f64, tolerance: f64) {
    assert!(
        (actual - expected).abs() < tolerance,
        "{actual} != {expected}"
    );
}

#[test]
fn constant_acceleration_advances_body_and_clock() {
    let (mut state, mut clock) = (REST, CLOCK);
    let wrench = Wrench {
        force_b: [4.0, 0.0, 0.0],
        ..ZERO_WRENCH
    };
    let mass = mass();
    state.step(&mut clock, &mass, wrench, [0.0; 3]).unwrap();
    assert_close(state.pos_ned[0], 0.0001, 1e-14);
    assert_close(state.vel_b[0], 0.02, 1e-14);
    assert_eq!((clock.tick, clock.time_ns), (1, CLOCK.dt_ns));

    for _ in 1..100 {
        state.step(&mut clock, &mass, wrench, [0.0; 3]).unwrap();
    }
    assert_close(state.pos_ned[0], 1.0, 1e-10);
    assert_close(state.vel_b[0], 2.0, 1e-10);
    assert_eq!(clock.tick, 100);
    assert_eq!(clock.time_ns, 1_000_000_000);
}
