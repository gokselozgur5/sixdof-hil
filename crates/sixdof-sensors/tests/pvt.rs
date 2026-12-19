use std::num::NonZeroU64;

use sixdof_dynamics::{RigidBody6Dof, SimClock};
use sixdof_sensors::{ideal_pvt, PeriodicSchedule, PvtQueue, PvtQueueError};

fn clock(time_ns: u64) -> SimClock {
    SimClock {
        tick: time_ns,
        time_ns,
        dt_ns: 1,
    }
}

fn state() -> RigidBody6Dof {
    RigidBody6Dof {
        pos_ned: [10.0, 20.0, -30.0],
        vel_b: [1.0, 2.0, 3.0],
        quat_nb: [0.0, 0.0, 0.0, 1.0],
        omega_b: [0.0; 3],
    }
}

#[test]
fn preserves_measurement_time_across_rate_changes() {
    let mut queue = PvtQueue::<3>::new();
    let sample = ideal_pvt(&state()).unwrap();
    assert_eq!(sample.position_ned, [10.0, 20.0, -30.0]);
    assert_eq!(sample.velocity_ned, [-1.0, -2.0, 3.0]);

    for (start, period, end) in [(0, 4, 8), (8, 2, 10)] {
        let mut schedule =
            PeriodicSchedule::new(NonZeroU64::new(period).unwrap(), start, clock(start));
        for time in start + 1..=end {
            if schedule.poll(clock(time)).unwrap().is_some() {
                queue.push(clock(time), sample, 8).unwrap();
            }
        }
    }

    assert_eq!(queue.pop_ready(clock(11)), None);
    for (measurement, deadline, delivery) in [(4, 12, 12), (8, 16, 17), (10, 18, 18)] {
        let observation = queue.pop_ready(clock(delivery)).unwrap();
        assert_eq!(observation.sample, sample);
        assert_eq!(observation.measurement_ns, measurement);
        assert_eq!(observation.deadline_ns, deadline);
        assert_eq!(observation.delivery_ns, delivery);
    }
    assert_eq!(queue.pop_ready(clock(18)), None);
}

#[test]
fn zero_delay_fills_and_reuses_the_queue_without_eviction() {
    let mut queue = PvtQueue::<2>::new();
    let sample = ideal_pvt(&state()).unwrap();
    queue.push(clock(1), sample, 0).unwrap();
    let immediate = queue.pop_ready(clock(1)).unwrap();
    assert_eq!(immediate.measurement_ns, 1);
    assert_eq!(immediate.deadline_ns, 1);
    assert_eq!(immediate.delivery_ns, 1);

    queue.push(clock(2), sample, 0).unwrap();
    queue.push(clock(3), sample, 0).unwrap();
    assert_eq!(queue.push(clock(5), sample, 0), Err(PvtQueueError::Full));
    assert_eq!(queue.pop_ready(clock(5)).unwrap().measurement_ns, 2);
    assert_eq!(queue.pop_ready(clock(5)).unwrap().measurement_ns, 3);
    assert_eq!(queue.pop_ready(clock(5)), None);

    queue.push(clock(4), sample, 0).unwrap();
    assert_eq!(queue.pop_ready(clock(5)).unwrap().measurement_ns, 4);

    let mut empty = PvtQueue::<0>::new();
    assert_eq!(empty.push(clock(1), sample, 0), Err(PvtQueueError::Full));
    assert_eq!(empty.pop_ready(clock(1)), None);
}

#[test]
fn rejected_times_preserve_pending_samples_and_measurement_order() {
    let mut queue = PvtQueue::<2>::new();
    let sample = ideal_pvt(&state()).unwrap();
    queue.push(clock(10), sample, 10).unwrap();
    assert_eq!(
        queue.push(clock(12), sample, 7),
        Err(PvtQueueError::DeadlineOutOfOrder)
    );
    assert_eq!(
        queue.push(clock(u64::MAX), sample, 1),
        Err(PvtQueueError::DeadlineOverflow)
    );
    assert_eq!(
        queue.push(clock(9), sample, 11),
        Err(PvtQueueError::MeasurementOutOfOrder)
    );
    queue.push(clock(11), sample, 9).unwrap();

    assert_eq!(queue.pop_ready(clock(19)), None);
    assert_eq!(queue.pop_ready(clock(20)).unwrap().measurement_ns, 10);
    assert_eq!(queue.pop_ready(clock(20)).unwrap().measurement_ns, 11);
    assert_eq!(
        queue.push(clock(10), sample, 10),
        Err(PvtQueueError::MeasurementOutOfOrder)
    );

    queue.push(clock(u64::MAX), sample, 0).unwrap();
    assert_eq!(
        queue.pop_ready(clock(u64::MAX)).unwrap().deadline_ns,
        u64::MAX
    );
}
