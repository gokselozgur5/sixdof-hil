use sixdof_dynamics::SimClock;
use sixdof_faults::{ObservationRule, SensorFault, SensorReplay, TickInterval};

fn clock(tick: u64) -> SimClock {
    SimClock {
        tick,
        time_ns: 100 + tick * 10,
        dt_ns: 10,
    }
}

fn rule(start: u64, end: u64, replacement: SensorFault) -> ObservationRule<SensorFault> {
    ObservationRule {
        interval: TickInterval::new(start, end).unwrap(),
        replacement,
    }
}

#[test]
fn replays_adjacent_freeze_and_bias_then_restores_truth() {
    let rules = [
        rule(1, 3, SensorFault::Freeze),
        rule(3, 5, SensorFault::Bias(0.5)),
    ];
    let mut replay = SensorReplay::new(&rules);
    let mut baseline = SensorReplay::new(&[]);
    let truth = [1.0, 2.0, 3.0, 4.0, 5.0, -0.0];
    let expected = [(1.0, 0), (1.0, 0), (1.0, 0), (4.5, 3), (5.5, 4), (-0.0, 5)];

    for (tick, (value, (expected_value, sample_tick))) in
        truth.into_iter().zip(expected).enumerate()
    {
        let now = clock(tick as u64);
        let original = baseline.observe(now, value).unwrap().unwrap();
        let observed = replay.observe(now, value).unwrap().unwrap();
        let expected_value: f64 = expected_value;
        assert_eq!(observed.value.to_bits(), expected_value.to_bits());
        assert_eq!(observed.clock, clock(sample_tick));
        if tick == 0 || tick == 5 {
            assert_eq!(observed.value.to_bits(), original.value.to_bits());
            assert_eq!(observed.clock, original.clock);
        }
    }
}

#[test]
fn initial_freeze_has_no_reading_even_after_reset() {
    let rules = [rule(0, 1, SensorFault::Freeze)];
    let mut replay = SensorReplay::new(&rules);
    for _ in 0..2 {
        assert_eq!(replay.observe(clock(0), 8.0), Ok(None));
        let fresh = replay.observe(clock(1), 9.0).unwrap().unwrap();
        assert_eq!(fresh.value, 9.0);
        assert_eq!(fresh.clock, clock(1));
        replay.reset();
    }
}

#[test]
fn invalid_inputs_leave_the_delivered_reading_and_tick_unchanged() {
    use sixdof_dynamics::SimError;

    let rules = [
        rule(1, 2, SensorFault::Bias(f64::MAX)),
        rule(2, 3, SensorFault::Freeze),
        rule(3, 4, SensorFault::Bias(f64::NAN)),
    ];
    let mut replay = SensorReplay::new(&rules);
    replay.observe(clock(0), 1.0).unwrap();

    assert_eq!(
        replay.observe(clock(1), f64::MAX),
        Err(SimError::NonFiniteState)
    );
    let prior = replay.observe(clock(1), 0.0).unwrap();
    assert_eq!(replay.observe(clock(1), 2.0), Err(SimError::OutOfOrderTick));
    assert_eq!(replay.observe(clock(0), 2.0), Err(SimError::OutOfOrderTick));
    assert_eq!(
        replay.observe(clock(2), f64::INFINITY),
        Err(SimError::NonFiniteState)
    );
    assert_eq!(replay.observe(clock(2), 2.0), Ok(prior));
    assert_eq!(replay.observe(clock(3), 3.0), Err(SimError::NonFiniteState));
    assert_eq!(replay.observe(clock(4), 4.0).unwrap().unwrap().value, 4.0);
}
