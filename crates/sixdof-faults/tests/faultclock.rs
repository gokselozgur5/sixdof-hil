use sixdof_dynamics::SimClock;
use sixdof_faults::{FaultClock, FaultInjector, ObservationRule, TickInterval};

fn clock(tick: u64) -> SimClock {
    SimClock {
        tick,
        time_ns: 0,
        dt_ns: 1,
    }
}

fn rule(start: u64, end: u64, replacement: i32) -> ObservationRule<i32> {
    ObservationRule {
        interval: TickInterval::new(start, end).unwrap(),
        replacement,
    }
}

#[test]
fn resolves_overlaps_at_each_tick_without_changing_truth() {
    let rules = [
        rule(4, 6, 40),
        rule(1, 8, 10),
        rule(2, 4, 20),
        rule(4, 5, 50),
    ];
    let mut script = FaultClock::new(&rules);
    let truth = 7;
    let expected = [7, 10, 20, 20, 50, 40, 10, 10, 7];

    for (tick, expected) in (0..).zip(expected) {
        assert_eq!(script.observe(clock(tick), &truth), expected, "tick {tick}");
        let mut observation = truth;
        script.apply(clock(tick), &mut observation).unwrap();
        assert_eq!(observation, expected, "tick {tick}");
        assert_eq!(truth, 7);
    }

    assert_eq!(script.observe(clock(2), &truth), 20);
}

#[test]
fn rejects_empty_and_reversed_intervals() {
    use sixdof_faults::InvalidTickRange;

    for (start, end) in [(0, 0), (3, 2), (u64::MAX, u64::MAX), (u64::MAX, 0)] {
        assert_eq!(
            TickInterval::new(start, end),
            Err(InvalidTickRange { start, end })
        );
    }
}

#[test]
fn handles_both_ends_of_the_tick_domain() {
    let rules = [rule(0, 1, 10), rule(u64::MAX - 1, u64::MAX, 20)];
    let script = FaultClock::new(&rules);

    for (tick, expected) in [(0, 10), (1, 7), (u64::MAX - 1, 20), (u64::MAX, 7)] {
        assert_eq!(script.observe(clock(tick), &7), expected, "tick {tick}");
    }
    assert_eq!(FaultClock::new(&[]).observe(clock(u64::MAX), &7), 7);
}
