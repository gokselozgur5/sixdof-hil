use sixdof_dynamics::{MassProperties, RigidBody6Dof, SimClock, SimError, Wrench};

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

#[test]
fn constant_yaw_matches_half_angle_quaternion() {
    let mut state = RigidBody6Dof {
        omega_b: [0.0, 0.0, 2.0],
        ..REST
    };
    let mut clock = CLOCK;
    let mass = mass();
    for _ in 0..100 {
        state
            .step(&mut clock, &mass, ZERO_WRENCH, [0.0; 3])
            .unwrap();
    }

    let half_angle = 1.0_f64;
    let expected = [half_angle.cos(), 0.0, 0.0, half_angle.sin()];
    for (actual, expected) in state.quat_nb.into_iter().zip(expected) {
        assert_close(actual, expected, 1e-9);
    }
    assert_eq!(state.omega_b, [0.0, 0.0, 2.0]);
    assert_close(state.quat_nb.into_iter().map(|q| q * q).sum(), 1.0, 1e-12);
}

#[test]
fn rejects_nonfinite_intermediate_position_without_committing() {
    let initial = RigidBody6Dof {
        pos_ned: [f64::MAX, 0.0, 0.0],
        vel_b: [f64::MAX, 0.0, 0.0],
        ..REST
    };
    let initial_clock = SimClock {
        dt_ns: 2_000_000_000,
        ..CLOCK
    };
    let (mut state, mut clock) = (initial, initial_clock);
    let mass = mass();
    assert!(state.derivative(&mass, ZERO_WRENCH, [0.0; 3]).is_ok());
    assert_eq!(
        state.step(&mut clock, &mass, ZERO_WRENCH, [0.0; 3]),
        Err(SimError::NonFiniteState)
    );
    assert_eq!((state, clock), (initial, initial_clock));
}

#[test]
fn rejects_invalid_or_terminal_clock_without_committing() {
    let initial = RigidBody6Dof {
        vel_b: [1.0, 0.0, 0.0],
        ..REST
    };
    let mass = mass();
    for (tick, time_ns, dt_ns, error) in [
        (0, 0, 0, SimError::InvalidStepSize),
        (u64::MAX, 0, CLOCK.dt_ns, SimError::OutOfOrderTick),
        (0, u64::MAX, CLOCK.dt_ns, SimError::OutOfOrderTick),
    ] {
        let initial_clock = SimClock {
            tick,
            time_ns,
            dt_ns,
        };
        let (mut state, mut clock) = (initial, initial_clock);
        assert_eq!(
            state.step(&mut clock, &mass, ZERO_WRENCH, [0.0; 3]),
            Err(error)
        );
        assert_eq!((state, clock), (initial, initial_clock));
    }
}

#[test]
fn coupled_motion_converges_at_fourth_order() {
    let integrate = |dt_ns| {
        let mut state = RigidBody6Dof {
            vel_b: [1.0, -0.5, 0.25],
            omega_b: [0.7, -0.4, 1.2],
            ..REST
        };
        let mut clock = SimClock { dt_ns, ..CLOCK };
        let wrench = Wrench {
            force_b: [2.0, 1.0, -0.5],
            torque_b: [0.5, -0.25, 0.75],
        };
        let mass = mass();
        for _ in 0..1_000_000_000 / dt_ns {
            state
                .step(&mut clock, &mass, wrench, [0.0, 0.0, 9.81])
                .unwrap();
        }
        state
    };
    let reference = integrate(1_250_000);
    let components = |state: RigidBody6Dof| {
        state
            .pos_ned
            .into_iter()
            .chain(state.vel_b)
            .chain(state.quat_nb)
            .chain(state.omega_b)
    };
    let error = |state| {
        components(state)
            .zip(components(reference))
            .map(|(actual, expected)| (actual - expected).abs())
            .fold(0.0, f64::max)
    };

    let coarse = error(integrate(40_000_000));
    let fine = error(integrate(20_000_000));
    let ratio = coarse / fine;
    assert!(
        (10.0..22.0).contains(&ratio),
        "error ratio {ratio}, coarse {coarse}, fine {fine}"
    );
}
