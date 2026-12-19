use std::num::NonZeroU64;

use sixdof_dynamics::{RigidBody6Dof, SimClock};
use sixdof_sensors::{ideal_pvt, PeriodicSchedule, PvtQueue};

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
