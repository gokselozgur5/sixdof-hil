use sixdof_dynamics::{EpochClock, MassProperties, RigidBody6Dof, SimClock, SimError, Wrench};

const DT_NS: u64 = 1_000_003;
const GRAVITY_NED: [f64; 3] = [0.0, 0.0, 9.80665];
const WRENCH: Wrench = Wrench {
    force_b: [1.0, -2.0, 3.0],
    torque_b: [0.3, 0.2, -0.1],
};

fn mass() -> MassProperties {
    MassProperties::new(2.0, [[2.0, 0.0, 0.0], [0.0, 3.0, 0.0], [0.0, 0.0, 4.0]]).unwrap()
}

fn body() -> RigidBody6Dof {
    RigidBody6Dof {
        pos_ned: [1.0, 2.0, -3.0],
        vel_b: [4.0, -1.0, 0.5],
        quat_nb: [1.0, 0.0, 0.0, 0.0],
        omega_b: [0.1, -0.2, 0.3],
    }
}

#[test]
fn epoch_steps_match_sim_clock_steps() {
    let mass = mass();
    let (mut expected, mut actual) = (body(), body());
    let mut sim = SimClock {
        tick: 0,
        time_ns: 0,
        dt_ns: DT_NS,
    };
    let mut epoch = EpochClock::new((1 << 53) + 1, DT_NS).unwrap();
    for _ in 0..100 {
        expected.step(&mut sim, &mass, WRENCH, GRAVITY_NED).unwrap();
        actual
            .step_epoch(&mut epoch, &mass, WRENCH, GRAVITY_NED)
            .unwrap();
        assert_eq!(epoch.elapsed_clock(), sim);
        assert_eq!(actual, expected);
    }
}

#[test]
fn absolute_time_overflow_leaves_body_and_clock_unchanged() {
    let mass = mass();
    let mut state = body();
    let mut clock = EpochClock::new(u64::MAX - 2, 2).unwrap();
    state
        .step_epoch(&mut clock, &mass, WRENCH, GRAVITY_NED)
        .unwrap();
    let before = (state, clock);
    assert_eq!(
        state.step_epoch(&mut clock, &mass, WRENCH, GRAVITY_NED),
        Err(SimError::OutOfOrderTick)
    );
    assert_eq!((state, clock), before);
}

#[test]
fn nonfinite_state_leaves_epoch_clock_unchanged() {
    let mass = mass();
    let initial = RigidBody6Dof {
        pos_ned: [f64::MAX, 0.0, 0.0],
        vel_b: [f64::MAX, 0.0, 0.0],
        ..body()
    };
    let initial_clock = EpochClock::new(0, 2_000_000_000).unwrap();
    let (mut state, mut clock) = (initial, initial_clock);
    assert_eq!(
        state.step_epoch(&mut clock, &mass, WRENCH, GRAVITY_NED),
        Err(SimError::NonFiniteState)
    );
    assert_eq!((state, clock), (initial, initial_clock));
}
