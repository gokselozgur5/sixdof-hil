use sixdof_dynamics::{EpochClock, SimError};

#[test]
fn unrepresentable_first_step_is_rejected() {
    assert_eq!(
        EpochClock::new(u64::MAX - 1, 2),
        Err(SimError::OutOfOrderTick)
    );
    assert_eq!(EpochClock::new(u64::MAX, 0), Err(SimError::InvalidStepSize));
}
