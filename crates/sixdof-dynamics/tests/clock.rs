use sixdof_dynamics::{MassProperties, RigidBody6Dof, SimClock, SimError, Wrench};

#[test]
fn advances_without_drift() {
    let mut clock = SimClock {
        tick: 0,
        time_ns: 0,
        dt_ns: 1_000_000,
    };
    for _ in 0..1_000 {
        clock.advance().unwrap();
    }

    assert_eq!(clock.tick, 1_000);
    assert_eq!(clock.time_ns, 1_000_000_000);
    assert_eq!(clock.dt_ns, 1_000_000);
}

#[test]
fn rejects_zero_step_without_changing_clock() {
    let original = SimClock {
        tick: 2,
        time_ns: 3,
        dt_ns: 0,
    };
    let mut clock = original;
    assert_eq!(clock.advance(), Err(SimError::InvalidStepSize));
    assert_eq!(clock, original);
}

#[test]
fn rejects_tick_overflow_without_changing_clock() {
    let mut clock = SimClock {
        tick: u64::MAX - 1,
        time_ns: 0,
        dt_ns: 1,
    };
    clock.advance().unwrap();
    assert_eq!(clock.tick, u64::MAX);
    assert_eq!(clock.time_ns, 1);

    let at_limit = clock;
    assert_eq!(clock.advance(), Err(SimError::OutOfOrderTick));
    assert_eq!(clock, at_limit);
}

#[test]
fn rejects_time_overflow_without_changing_clock() {
    let mut clock = SimClock {
        tick: 0,
        time_ns: u64::MAX - 2,
        dt_ns: 2,
    };
    clock.advance().unwrap();
    assert_eq!(clock.tick, 1);
    assert_eq!(clock.time_ns, u64::MAX);

    let at_limit = clock;
    assert_eq!(clock.advance(), Err(SimError::OutOfOrderTick));
    assert_eq!(clock, at_limit);
}

#[test]
fn long_run_matches_wide_integer_elapsed_time() {
    // Above 2^53, f64 cannot represent every integer nanosecond.
    const START_NS: u64 = 1 << 53;
    const DT_NS: u64 = 1_000_003;
    let mut clock = SimClock {
        tick: 0,
        time_ns: START_NS,
        dt_ns: DT_NS,
    };

    for tick in 1_u64..=1_000_000 {
        let expected_ns = u128::from(START_NS) + u128::from(tick) * u128::from(DT_NS);
        assert_eq!(clock.advance(), Ok(()), "advance to tick {tick}");
        assert_eq!(
            (clock.tick, u128::from(clock.time_ns), clock.dt_ns),
            (tick, expected_ns, DT_NS),
            "clock after advancing to tick {tick}"
        );
    }
}

#[test]
fn body_and_clock_stay_unchanged_after_terminal_step() {
    const DT_NS: u64 = 1_000_003;
    let mass =
        MassProperties::new(1.0, [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]]).unwrap();
    let wrench = Wrench {
        force_b: [0.0; 3],
        torque_b: [0.0; 3],
    };
    let initial_body = RigidBody6Dof {
        pos_ned: [1.0, 2.0, 3.0],
        vel_b: [1.0, 2.0, 3.0],
        quat_nb: [0.5; 4],
        omega_b: [0.1, 0.2, 0.3],
    };

    for (tick, time_ns, terminal_tick, terminal_time_ns) in [
        (u64::MAX - 1, 0, u64::MAX, DT_NS),
        (0, u64::MAX - DT_NS, 1, u64::MAX),
        (0, u64::MAX - DT_NS - 1, 1, u64::MAX - 1),
    ] {
        let mut body = initial_body;
        let mut clock = SimClock {
            tick,
            time_ns,
            dt_ns: DT_NS,
        };
        let input = clock;

        let result = body.step(&mut clock, &mass, wrench, [0.0; 3]);
        assert_eq!(result, Ok(()), "last valid step from {input:?}");
        assert_ne!(body.pos_ned, initial_body.pos_ned, "step from {input:?}");
        let actual = (clock.tick, clock.time_ns, clock.dt_ns);
        assert_eq!(
            actual,
            (terminal_tick, terminal_time_ns, DT_NS),
            "{input:?}"
        );

        let (last_body, last_clock) = (body, clock);
        let result = body.step(&mut clock, &mass, wrench, [0.0; 3]);
        assert_eq!(result, Err(SimError::OutOfOrderTick), "{last_clock:?}");
        assert_eq!((body, clock), (last_body, last_clock), "{input:?}");
    }
}
