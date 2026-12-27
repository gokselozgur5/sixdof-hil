use crate::baro::PressureLag;
use crate::{
    ideal_imu, ideal_pvt, imu_at_offset, imu_in_mount_frame, magnetic_reading, quantize,
    simulated_pressure, IdealImuSample, ImuBiasWalk, ImuCalibration, ImuCalibrationError,
    ImuWhiteNoise, MagnetometerError, MountError, PeriodicSchedule, PvtSample, QuantizeError,
};
use sixdof_dynamics::{RigidBody6Dof, SimClock, SimError};
use std::num::NonZeroU64;

/// Common mixed-rate sampling interface for simulated sensors.
///
/// # Errors
/// In the wrappers of this crate, one call that covers more than one deadline
/// returns [`SimError::OutOfOrderTick`]. A failed call stores neither the clock
/// nor the schedule, so every call at the same or a later time covers those
/// deadlines again. The error is permanent for a clock that only moves forward,
/// and the sensor must be rebuilt.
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
    lag: Option<PressureLag>,
}

impl BaroSensor {
    pub fn new(period_ns: NonZeroU64, first_ns: u64, start: SimClock) -> Self {
        Self {
            schedule: PeriodicSchedule::new(period_ns, first_ns, start),
            last: start,
            lag: None,
        }
    }

    /// Enable or reset first-order pressure lag, in pascals and seconds.
    ///
    /// # Errors
    /// Rejects a nonpositive or nonfinite response time or initial pressure,
    /// leaving the sensor unchanged.
    pub fn reset_pressure_lag(
        &mut self,
        initial_pressure_pa: f64,
        response_time_s: f64,
    ) -> Result<(), SimError> {
        self.lag = Some(PressureLag::new(initial_pressure_pa, response_time_s)?);
        Ok(())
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
        let pressure = match &mut self.lag {
            Some(lag) => lag.advance(pressure, clock.time_ns - self.last.time_ns),
            None => pressure,
        };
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

fn finite3(values: [f64; 3]) -> bool {
    values.into_iter().all(f64::is_finite)
}

fn add_noisy_imu(
    ideal: IdealImuSample,
    white: IdealImuSample,
    bias: IdealImuSample,
) -> Result<IdealImuSample, SimError> {
    let sample = IdealImuSample {
        angular_rate_b: std::array::from_fn(|i| {
            ideal.angular_rate_b[i] + white.angular_rate_b[i] + bias.angular_rate_b[i]
        }),
        specific_force_b: std::array::from_fn(|i| {
            ideal.specific_force_b[i] + white.specific_force_b[i] + bias.specific_force_b[i]
        }),
    };
    if finite3(sample.angular_rate_b) && finite3(sample.specific_force_b) {
        Ok(sample)
    } else {
        Err(SimError::NonFiniteState)
    }
}

/// Count size and clip limit for one three-axis IMU triad.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct AxisQuantizer {
    pub scale: [f64; 3],
    pub limit: [u32; 3],
}

type Saturation = [[bool; 3]; 2];

fn quantize_imu(
    mut sample: IdealImuSample,
    [gyro, accel]: [Option<AxisQuantizer>; 2],
) -> Result<(IdealImuSample, Saturation), SimError> {
    let mut saturated = [[false; 3]; 2];
    let triads = [
        (gyro, &mut sample.angular_rate_b),
        (accel, &mut sample.specific_force_b),
    ];
    for ((quantizer, values), flags) in triads.into_iter().zip(&mut saturated) {
        if let Some(q) = quantizer {
            let out = quantize(*values, q.scale, q.limit).map_err(|_| SimError::NonFiniteState)?;
            (*values, *flags) = (out.value, out.saturated);
        }
    }
    Ok((sample, saturated))
}

pub struct ImuSensor {
    schedule: PeriodicSchedule,
    last: SimClock,
    period_ns: u64,
    acceleration_ned: [f64; 3],
    gravity_ned: [f64; 3],
    angular_acceleration_b: [f64; 3],
    offset_b: [f64; 3],
    sensor_from_body: [[f64; 3]; 3],
    white: ImuWhiteNoise,
    walk: ImuBiasWalk,
    calibration: ImuCalibration,
    quantizers: [Option<AxisQuantizer>; 2],
    saturated: Saturation,
}

impl ImuSensor {
    #[allow(clippy::too_many_arguments)]
    pub fn new(
        period_ns: NonZeroU64,
        first_ns: u64,
        start: SimClock,
        acceleration_ned: [f64; 3],
        gravity_ned: [f64; 3],
        white_seed: u64,
        walk_seed: u64,
        gyro_white: [f64; 3],
        accel_white: [f64; 3],
        gyro_walk: [f64; 3],
        accel_walk: [f64; 3],
    ) -> Result<Self, SimError> {
        if !finite3(acceleration_ned) || !finite3(gravity_ned) {
            return Err(SimError::NonFiniteState);
        }
        let white = ImuWhiteNoise::new(white_seed, gyro_white, accel_white)
            .map_err(|_| SimError::NonFiniteState)?;
        let walk = ImuBiasWalk::new(walk_seed, gyro_walk, accel_walk)
            .map_err(|_| SimError::NonFiniteState)?;
        Ok(Self {
            schedule: PeriodicSchedule::new(period_ns, first_ns, start),
            last: start,
            period_ns: period_ns.get(),
            acceleration_ned,
            gravity_ned,
            angular_acceleration_b: [0.0; 3],
            offset_b: [0.0; 3],
            sensor_from_body: [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]],
            white,
            walk,
            calibration: ImuCalibration::IDENTITY,
            quantizers: [None; 2],
            saturated: [[false; 3]; 2],
        })
    }

    /// Replace the calibration applied to ideal readings before noise and bias.
    ///
    /// # Errors
    /// Rejects nonfinite coefficients, leaving the sensor unchanged.
    pub fn set_calibration(
        &mut self,
        calibration: ImuCalibration,
    ) -> Result<(), ImuCalibrationError> {
        calibration.apply(IdealImuSample {
            angular_rate_b: [0.0; 3],
            specific_force_b: [0.0; 3],
        })?;
        self.calibration = calibration;
        Ok(())
    }

    /// Set the acceleration of the center of mass, including gravity.
    ///
    /// The vector is in north/east/down axes, in meters per second squared, and
    /// is held until the next call.
    ///
    /// # Errors
    /// Rejects nonfinite values, leaving the sensor unchanged.
    pub fn set_acceleration(&mut self, acceleration_ned: [f64; 3]) -> Result<(), SimError> {
        if !finite3(acceleration_ned) {
            return Err(SimError::NonFiniteState);
        }
        self.acceleration_ned = acceleration_ned;
        Ok(())
    }

    /// Set the sensor position relative to the center of mass, in meters.
    ///
    /// Both vectors are in forward/right/down body axes. The state does not
    /// carry the angular acceleration (radians per second squared), so it is
    /// held constant until the next call, like the value of
    /// [`set_acceleration`](Self::set_acceleration).
    ///
    /// # Errors
    /// Rejects nonfinite values, leaving the sensor unchanged.
    pub fn set_mounting_offset(
        &mut self,
        offset_b: [f64; 3],
        angular_acceleration_b: [f64; 3],
    ) -> Result<(), SimError> {
        if !finite3(offset_b) || !finite3(angular_acceleration_b) {
            return Err(SimError::NonFiniteState);
        }
        self.offset_b = offset_b;
        self.angular_acceleration_b = angular_acceleration_b;
        Ok(())
    }

    /// Set the rotation from body axes to sensor axes; each row is one sensor axis.
    ///
    /// Later samples are in sensor axes, and so are the calibration, the noise,
    /// the quantizers and [`saturated`](Self::saturated). The rotation is applied
    /// after the lever arm of [`set_mounting_offset`](Self::set_mounting_offset),
    /// whose vectors stay in body axes.
    ///
    /// # Errors
    /// Rejects a matrix that [`imu_in_mount_frame`] rejects, leaving the sensor
    /// unchanged.
    pub fn set_mounting_rotation(
        &mut self,
        sensor_from_body: [[f64; 3]; 3],
    ) -> Result<(), MountError> {
        let zero = IdealImuSample {
            angular_rate_b: [0.0; 3],
            specific_force_b: [0.0; 3],
        };
        imu_in_mount_frame(zero, sensor_from_body)?;
        self.sensor_from_body = sensor_from_body;
        Ok(())
    }

    /// Set the gyro and accelerometer quantizers; `None` leaves a triad as is.
    ///
    /// # Errors
    /// Rejects an invalid scale, leaving the sensor unchanged.
    pub fn set_quantizers(
        &mut self,
        gyro: Option<AxisQuantizer>,
        accel: Option<AxisQuantizer>,
    ) -> Result<(), QuantizeError> {
        for q in [gyro, accel].into_iter().flatten() {
            quantize([0.0; 3], q.scale, q.limit)?;
        }
        self.quantizers = [gyro, accel];
        Ok(())
    }

    /// Clipped axes of the last emitted sample, gyro then accelerometer.
    pub fn saturated(&self) -> [[bool; 3]; 2] {
        self.saturated
    }
}

impl<Rng> SensorModel<Rng> for ImuSensor {
    type Sample = IdealImuSample;

    fn sample(
        &mut self,
        clock: SimClock,
        state: &RigidBody6Dof,
        _rng: &mut Rng,
    ) -> Result<Option<Self::Sample>, SimError> {
        if !clock_step(clock, self.last)? {
            return Ok(None);
        }
        let central = ideal_imu(state, self.acceleration_ned, self.gravity_ned)?;
        let ideal = imu_at_offset(central, self.angular_acceleration_b, self.offset_b)?;
        let ideal = imu_in_mount_frame(ideal, self.sensor_from_body)
            .map_err(|_| SimError::NonFiniteState)?;
        let (next, due) = probe_schedule(&self.schedule, clock)?;
        if !due {
            self.schedule = next;
            self.last = clock;
            return Ok(None);
        }
        let white_saved = self.white.clone();
        let walk_saved = self.walk.clone();
        let drawn = self
            .white
            .sample(self.period_ns)
            .map_err(|_| SimError::NonFiniteState)
            .and_then(|white| {
                let bias = self
                    .walk
                    .sample(self.period_ns)
                    .map_err(|_| SimError::NonFiniteState)?;
                let measured = self
                    .calibration
                    .apply(ideal)
                    .map_err(|_| SimError::NonFiniteState)?;
                add_noisy_imu(measured, white, bias)
            })
            .and_then(|sample| quantize_imu(sample, self.quantizers));
        match drawn {
            Ok((sample, saturated)) => {
                self.saturated = saturated;
                self.schedule = next;
                self.last = clock;
                Ok(Some(sample))
            }
            Err(error) => {
                self.white = white_saved;
                self.walk = walk_saved;
                Err(error)
            }
        }
    }
}
