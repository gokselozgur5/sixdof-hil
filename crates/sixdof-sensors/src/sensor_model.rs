use crate::PeriodicSchedule;
use sixdof_dynamics::{RigidBody6Dof, SimClock, SimError};

/// Common mixed-rate sampling interface for simulated sensors.
pub trait SensorModel<Rng> {
    type Sample: Copy;
    fn sample(
        &mut self,
        clock: SimClock,
        state: &RigidBody6Dof,
        rng: &mut Rng,
    ) -> Result<Option<Self::Sample>, SimError>;
}

fn clock_step(clock: SimClock, last: SimClock) -> Result<bool, SimError> {
    if clock.dt_ns == 0 {
        return Err(SimError::InvalidStepSize);
    }
    if (clock.tick, clock.time_ns) == (last.tick, last.time_ns) {
        return Ok(false);
    }
    if clock.tick <= last.tick || clock.time_ns <= last.time_ns {
        return Err(SimError::OutOfOrderTick);
    }
    Ok(true)
}

fn probe_schedule(
    schedule: &PeriodicSchedule,
    clock: SimClock,
) -> Result<(PeriodicSchedule, bool), SimError> {
    let mut next = schedule.clone();
    let due = match next.poll(clock).map_err(|_| SimError::OutOfOrderTick)? {
        None => false,
        Some(range) if *range.start() == *range.end() => true,
        Some(_) => return Err(SimError::OutOfOrderTick),
    };
    Ok((next, due))
}
