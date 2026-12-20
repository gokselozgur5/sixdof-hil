use crate::{
    ideal_pvt, magnetic_reading, simulated_pressure, MagnetometerError, PeriodicSchedule, PvtSample,
};
use sixdof_dynamics::{RigidBody6Dof, SimClock, SimError};
use std::num::NonZeroU64;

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

/// Barometer wrapper that samples ISA pressure on a periodic schedule.
pub struct BaroSensor {
    schedule: PeriodicSchedule,
    last: SimClock,
}

impl BaroSensor {
    pub fn new(period_ns: NonZeroU64, first_ns: u64, start: SimClock) -> Self {
        Self {
            schedule: PeriodicSchedule::new(period_ns, first_ns, start),
            last: start,
        }
    }
}

impl<Rng> SensorModel<Rng> for BaroSensor {
    type Sample = f64;

    fn sample(
        &mut self,
        clock: SimClock,
        state: &RigidBody6Dof,
        _rng: &mut Rng,
    ) -> Result<Option<Self::Sample>, SimError> {
        if !clock_step(clock, self.last)? {
            return Ok(None);
        }
        let pressure =
            simulated_pressure(-state.pos_ned[2]).map_err(|_| SimError::NonFiniteState)?;
        let (next, due) = probe_schedule(&self.schedule, clock)?;
        self.schedule = next;
        self.last = clock;
        Ok(due.then_some(pressure))
    }
}

/// Zero-latency PVT wrapper that samples ideal position and velocity.
pub struct PvtSensor {
    schedule: PeriodicSchedule,
    last: SimClock,
}

impl PvtSensor {
    pub fn new(period_ns: NonZeroU64, first_ns: u64, start: SimClock) -> Self {
        Self {
            schedule: PeriodicSchedule::new(period_ns, first_ns, start),
            last: start,
        }
    }
}

impl<Rng> SensorModel<Rng> for PvtSensor {
    type Sample = PvtSample;

    fn sample(
        &mut self,
        clock: SimClock,
        state: &RigidBody6Dof,
        _rng: &mut Rng,
    ) -> Result<Option<Self::Sample>, SimError> {
        if !clock_step(clock, self.last)? {
            return Ok(None);
        }
        let sample = ideal_pvt(state)?;
        let (next, due) = probe_schedule(&self.schedule, clock)?;
        self.schedule = next;
        self.last = clock;
        Ok(due.then_some(sample))
    }
}

fn map_mag(error: MagnetometerError) -> SimError {
    match error {
        MagnetometerError::Rotation(error) => error,
        MagnetometerError::NonFiniteCalibration | MagnetometerError::NonFiniteReading => {
            SimError::NonFiniteState
        }
    }
}

/// Magnetometer wrapper that samples a body-frame field on a periodic schedule.
pub struct MagSensor {
    schedule: PeriodicSchedule,
    last: SimClock,
    field_ned: [f64; 3],
    soft_iron: [[f64; 3]; 3],
    hard_iron: [f64; 3],
}

impl MagSensor {
    pub fn new(
        period_ns: NonZeroU64,
        first_ns: u64,
        start: SimClock,
        field_ned: [f64; 3],
        soft_iron: [[f64; 3]; 3],
        hard_iron: [f64; 3],
    ) -> Self {
        Self {
            schedule: PeriodicSchedule::new(period_ns, first_ns, start),
            last: start,
            field_ned,
            soft_iron,
            hard_iron,
        }
    }
}

impl<Rng> SensorModel<Rng> for MagSensor {
    type Sample = [f64; 3];

    fn sample(
        &mut self,
        clock: SimClock,
        state: &RigidBody6Dof,
        _rng: &mut Rng,
    ) -> Result<Option<Self::Sample>, SimError> {
        if !clock_step(clock, self.last)? {
            return Ok(None);
        }
        let reading = magnetic_reading(
            state.quat_nb,
            self.field_ned,
            self.soft_iron,
            self.hard_iron,
        )
        .map_err(map_mag)?;
        let (next, due) = probe_schedule(&self.schedule, clock)?;
        self.schedule = next;
        self.last = clock;
        Ok(due.then_some(reading))
    }
}
