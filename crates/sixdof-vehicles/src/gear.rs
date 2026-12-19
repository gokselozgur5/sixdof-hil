/// Error evaluating a landing-gear contact.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum GearError {
    NonFiniteParameter,
    NonPositiveStiffness,
    NegativeDamping,
    Dynamics(sixdof_dynamics::SimError),
}

/// A body-fixed contact point above a horizontal ground plane.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct GearContact {
    offset_b: [f64; 3],
    ground_down_m: f64,
    stiffness_n_per_m: f64,
    damping_n_s_per_m: f64,
}

impl GearContact {
    /// Creates a contact with a body-frame offset and NED ground depth in meters.
    ///
    /// # Errors
    /// All parameters must be finite, stiffness must be positive, and damping
    /// must be nonnegative.
    pub fn new(
        offset_b: [f64; 3],
        ground_down_m: f64,
        stiffness_n_per_m: f64,
        damping_n_s_per_m: f64,
    ) -> Result<Self, GearError> {
        let scalars = [ground_down_m, stiffness_n_per_m, damping_n_s_per_m];
        if !offset_b.into_iter().chain(scalars).all(f64::is_finite) {
            return Err(GearError::NonFiniteParameter);
        }
        if stiffness_n_per_m <= 0.0 {
            return Err(GearError::NonPositiveStiffness);
        }
        if damping_n_s_per_m < 0.0 {
            return Err(GearError::NegativeDamping);
        }
        Ok(Self {
            offset_b,
            ground_down_m,
            stiffness_n_per_m,
            damping_n_s_per_m,
        })
    }
}
