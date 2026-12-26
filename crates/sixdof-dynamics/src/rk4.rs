use crate::{normalize_quaternion, MassProperties, RigidBody6Dof};
use crate::{EpochClock, SimClock, SimError, StateDerivative, Wrench};

impl RigidBody6Dof {
    /// Advances the body and clock together, holding the body wrench and NED gravity fixed.
    pub fn step(
        &mut self,
        clock: &mut SimClock,
        mass: &MassProperties,
        wrench: Wrench,
        gravity_ned: [f64; 3],
    ) -> Result<(), SimError> {
        let mut next_clock = *clock;
        next_clock.advance()?;
        let dt = clock.dt_ns as f64 * 1e-9;
        let evaluate = |state: Self| state.derivative(mass, wrench, gravity_ned);
        let k1 = evaluate(*self)?;
        let k2 = evaluate(self.offset([k1], [dt / 2.0]))?;
        let k3 = evaluate(self.offset([k2], [dt / 2.0]))?;
        let k4 = evaluate(self.offset([k3], [dt]))?;
        let mut next = self.offset([k1, k2, k3, k4], [dt / 6.0, dt / 3.0, dt / 3.0, dt / 6.0]);
        next.quat_nb = normalize_quaternion(next.quat_nb)?;
        if ![next.pos_ned, next.vel_b, next.omega_b]
            .into_iter()
            .flatten()
            .all(f64::is_finite)
        {
            return Err(SimError::NonFiniteState);
        }
        *self = next;
        *clock = next_clock;
        Ok(())
    }
    /// Advances like [Self::step], timed by an epoch clock.
    ///
    /// Elapsed time matches a [SimClock] run. Every error, including overflow
    /// of absolute time, leaves both the body and the clock unchanged.
    pub fn step_epoch(
        &mut self,
        clock: &mut EpochClock,
        mass: &MassProperties,
        wrench: Wrench,
        gravity_ned: [f64; 3],
    ) -> Result<(), SimError> {
        let mut next_clock = *clock;
        next_clock.advance()?;
        let mut elapsed = clock.elapsed_clock();
        self.step(&mut elapsed, mass, wrench, gravity_ned)?;
        *clock = next_clock;
        Ok(())
    }
    fn offset<const S: usize>(&self, stages: [StateDerivative; S], weights: [f64; S]) -> Self {
        Self {
            pos_ned: offset(self.pos_ned, stages.map(|k| k.pos_dot_ned), weights),
            vel_b: offset(self.vel_b, stages.map(|k| k.vel_dot_b), weights),
            quat_nb: offset(self.quat_nb, stages.map(|k| k.quat_dot_nb), weights),
            omega_b: offset(self.omega_b, stages.map(|k| k.omega_dot_b), weights),
        }
    }
}

fn offset<const N: usize, const S: usize>(x: [f64; N], k: [[f64; N]; S], w: [f64; S]) -> [f64; N] {
    std::array::from_fn(|i| x[i] + (0..S).fold(0.0, |sum, j| sum + w[j] * k[j][i]))
}
