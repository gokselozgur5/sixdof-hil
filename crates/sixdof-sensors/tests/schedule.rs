use sixdof_dynamics::SimClock;
use sixdof_sensors::PeriodicSchedule;
use std::num::NonZeroU64;

fn clock(tick: u64, time_ns: u64, dt_ns: u64) -> SimClock {
    SimClock {
        tick,
        time_ns,
        dt_ns,
    }
}

#[test]
fn two_rates_match_closed_form_over_a_long_run() {
    const STEPS: u64 = 100_000;
    const STEP_NS: u64 = 10;
    let start = clock(0, 0, STEP_NS);
    let rates = [(37_u64, 3_u64), (61, 19)];
    let mut schedules = rates.map(|(period, phase)| {
        PeriodicSchedule::new(NonZeroU64::new(period).unwrap(), phase, start)
    });
    let mut actual = [Vec::new(), Vec::new()];
    let mut sim_clock = start;
    for _ in 0..STEPS {
        sim_clock.advance().unwrap();
        for (schedule, samples) in schedules.iter_mut().zip(&mut actual) {
            if let Some(indices) = schedule.poll(sim_clock).unwrap() {
                samples.extend(indices.map(|index| (sim_clock.tick, index)));
            }
        }
    }

    for ((period, phase), actual) in rates.into_iter().zip(actual) {
        let expected: Vec<_> = (0..)
            .map(|index| ((phase + index * period).div_ceil(STEP_NS), index))
            .take_while(|&(tick, _)| tick <= STEPS)
            .collect();
        assert_eq!(actual, expected, "period {period}, phase {phase}");
    }
}

#[test]
fn large_ticks_preserve_phase_across_repeats_and_clock_errors() {
    use sixdof_sensors::ClockOrderError;

    let mut sim_clock = clock(4, 12, 22);
    let mut schedule = PeriodicSchedule::new(NonZeroU64::new(5).unwrap(), 2, sim_clock);
    assert_eq!(schedule.poll(sim_clock), Ok(None));

    sim_clock.advance().unwrap();
    assert_eq!(schedule.poll(sim_clock), Ok(Some(3..=6)));
    assert_eq!(schedule.deadline_ns(3), Ok(17));
    assert_eq!(schedule.deadline_ns(6), Ok(32));
    assert_eq!(schedule.poll(sim_clock), Ok(None));
    assert_eq!(schedule.poll(clock(5, 42, 8)), Err(ClockOrderError));
    assert_eq!(schedule.poll(clock(6, 33, 8)), Err(ClockOrderError));

    sim_clock.dt_ns = 1;
    sim_clock.advance().unwrap();
    assert_eq!(schedule.poll(sim_clock), Ok(None));
    sim_clock.dt_ns = 2;
    sim_clock.advance().unwrap();
    assert_eq!(schedule.poll(sim_clock), Ok(Some(7..=7)));
}

#[test]
fn a_maximum_span_reports_every_due_index_as_one_range() {
    let mut sim_clock = clock(0, 0, u64::MAX);
    let mut schedule = PeriodicSchedule::new(NonZeroU64::MIN, 0, sim_clock);

    sim_clock.advance().unwrap();
    assert_eq!(schedule.poll(sim_clock), Ok(Some(1..=u64::MAX)));
    assert_eq!(schedule.deadline_ns(u64::MAX), Ok(u64::MAX));
    assert_eq!(schedule.poll(sim_clock), Ok(None));
}

#[test]
fn unrepresentable_deadlines_return_a_typed_error() {
    use sixdof_sensors::DeadlineOverflow;

    let mut sim_clock = clock(0, u64::MAX - 4, 4);
    let mut schedule = PeriodicSchedule::new(NonZeroU64::new(3).unwrap(), u64::MAX - 3, sim_clock);

    sim_clock.advance().unwrap();
    assert_eq!(schedule.poll(sim_clock), Ok(Some(0..=1)));
    assert_eq!(schedule.deadline_ns(1), Ok(u64::MAX));
    assert_eq!(schedule.deadline_ns(2), Err(DeadlineOverflow));
    assert_eq!(schedule.deadline_ns(u64::MAX), Err(DeadlineOverflow));
}
