use sixdof_dynamics::SimClock;
use sixdof_sensors::PeriodicSchedule;
use std::num::NonZeroU64;

const PERIOD_NS: u64 = 100;

fn schedule(first_ns: u64, start: SimClock) -> PeriodicSchedule {
    PeriodicSchedule::new(NonZeroU64::new(PERIOD_NS).unwrap(), first_ns, start)
}

fn due_deadlines(schedule: &mut PeriodicSchedule, clock: SimClock) -> Vec<u64> {
    let due = schedule.poll(clock).unwrap();
    due.into_iter()
        .flatten()
        .map(|index| schedule.deadline_ns(index).unwrap())
        .collect()
}

#[test]
fn equal_periods_keep_their_own_offsets_in_one_coarse_tick() {
    let mut clock = SimClock {
        tick: 0,
        time_ns: 0,
        dt_ns: 450,
    };
    let mut early = schedule(10, clock);
    let mut late = schedule(70, clock);

    clock.advance().unwrap();
    assert_eq!(due_deadlines(&mut early, clock), [10, 110, 210, 310, 410]);
    assert_eq!(due_deadlines(&mut late, clock), [70, 170, 270, 370]);
}
