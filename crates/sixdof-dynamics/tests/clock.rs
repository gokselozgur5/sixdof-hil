use sixdof_dynamics::{SimClock, SimError};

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
