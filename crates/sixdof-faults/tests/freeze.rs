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
