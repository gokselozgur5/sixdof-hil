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

#[test]
fn epoch_shift_preserves_exact_elapsed_time_at_identical_ticks() {
    const EPOCH_NS: u64 = (1 << 53) + 1;
    const DT_NS: u64 = 1_000_003;
    let mut unshifted = EpochClock::new(0, DT_NS).unwrap();
    let mut shifted = EpochClock::new(EPOCH_NS, DT_NS).unwrap();

    for tick in 0..=1_000 {
        let elapsed_ns = tick * DT_NS;
        assert_eq!(shifted.elapsed_clock(), unshifted.elapsed_clock());
        assert_eq!(shifted.elapsed_clock().tick, tick);
        assert_eq!(shifted.elapsed_clock().time_ns, elapsed_ns);
        assert_eq!(shifted.absolute_time_ns(), EPOCH_NS + elapsed_ns);
        assert_eq!(unshifted.absolute_time_ns(), elapsed_ns);

        shifted.advance().unwrap();
        unshifted.advance().unwrap();
    }
}

#[test]
fn absolute_overflow_leaves_the_clock_unchanged() {
    let mut clock = EpochClock::new(u64::MAX - 2, 2).unwrap();
    let start_ns = clock.absolute_time_ns();
    clock.advance().unwrap();
    assert_eq!(clock.absolute_time_ns(), u64::MAX);
    assert_eq!(clock.absolute_time_ns() - start_ns, 2);

    let at_limit = clock;
    assert_eq!(clock.advance(), Err(SimError::OutOfOrderTick));
    assert_eq!(clock, at_limit);
}
