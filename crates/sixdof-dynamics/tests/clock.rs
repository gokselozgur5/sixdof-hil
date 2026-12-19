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
