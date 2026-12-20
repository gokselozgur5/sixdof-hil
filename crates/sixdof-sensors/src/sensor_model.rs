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
