use sixdof_dynamics::{EpochClock, SimError};

#[test]
fn unrepresentable_first_step_is_rejected() {
    assert_eq!(
        EpochClock::new(u64::MAX - 1, 2),
        Err(SimError::OutOfOrderTick)
    );
    assert_eq!(EpochClock::new(u64::MAX, 0), Err(SimError::InvalidStepSize));
}

#[test]
fn absolute_time_starts_at_the_epoch() {
    let clock = EpochClock::new((1 << 53) + 1, 1_000_003).unwrap();
    assert_eq!(clock.absolute_time_ns(), (1 << 53) + 1);
    assert_eq!(clock.elapsed_clock().time_ns, 0);
}
