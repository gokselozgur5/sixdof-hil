use sixdof_dynamics::{body_to_ned, ned_to_body, RigidBody6Dof, SimError, Wrench};
use sixdof_env::{sum_body_wrench, AppliedLoad};
use std::fmt;

/// Error evaluating a landing-gear contact.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum GearError {
    NonFiniteParameter,
    NonPositiveStiffness,
    NegativeDamping,
    DegenerateNormal,
    NonUpwardNormal,
    Dynamics(sixdof_dynamics::SimError),
}

impl fmt::Display for GearError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::NonFiniteParameter => f.write_str("gear contact parameter is not finite"),
            Self::NonPositiveStiffness => f.write_str("gear stiffness must be strictly positive"),
            Self::NegativeDamping => f.write_str("gear damping must not be negative"),
            Self::DegenerateNormal => f.write_str("ground normal has zero length"),
            Self::NonUpwardNormal => f.write_str("ground normal must point upward"),
            Self::Dynamics(error) => write!(f, "gear contact dynamics failed: {error}"),
        }
    }
}

impl std::error::Error for GearError {
    fn source(&self) -> Option<&(dyn std::error::Error + 'static)> {
        match self {
            Self::Dynamics(error) => Some(error),
            Self::NonFiniteParameter
            | Self::NonPositiveStiffness
            | Self::NegativeDamping
            | Self::DegenerateNormal
            | Self::NonUpwardNormal => None,
        }
    }
}

/// A body-fixed contact point above a flat ground plane.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct GearContact {
    offset_b: [f64; 3],
    ground_down_m: f64,
    normal_ned: [f64; 3],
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
            normal_ned: [0.0, 0.0, -1.0],
            stiffness_n_per_m,
            damping_n_s_per_m,
        })
    }

    /// Inclines the ground plane to the given outward normal in NED.
    ///
    /// The plane still crosses the NED down axis at the ground depth, and the
    /// normal need not have unit length. A new contact is level: `[0, 0, -1]`.
    ///
    /// There is no slope limit: a normal is accepted however close to horizontal
    /// it is, as long as its down component does not round to zero when the
    /// normal is scaled to unit length. The ground depth has almost no effect on
    /// the load of a nearly vertical plane.
    ///
    /// # Errors
    /// The normal must be finite and nonzero, and the stored unit normal must
    /// have a strictly negative down component.
    pub fn with_normal(self, normal_ned: [f64; 3]) -> Result<Self, GearError> {
        if !normal_ned.into_iter().all(f64::is_finite) {
            return Err(GearError::NonFiniteParameter);
        }
        // Scale by the largest component so the length cannot over or underflow.
        let largest = normal_ned.into_iter().map(f64::abs).fold(0.0, f64::max);
        if largest == 0.0 {
            return Err(GearError::DegenerateNormal);
        }
        let scaled = normal_ned.map(|axis| axis / largest);
        let length = dot(scaled, scaled).sqrt();
        let unit = scaled.map(|axis| axis / length);
        // Test the stored value: scaling can round a tiny down component to zero.
        if unit[2] >= 0.0 {
            return Err(GearError::NonUpwardNormal);
        }
        Ok(Self {
            normal_ned: unit,
            ..self
        })
    }

    /// Evaluates the normal load from penetration and point velocity.
    ///
    /// Returns `None` on or outside the plane, or when the reaction clamps to zero.
    /// This stateless calculation uses the caller's current simulation state.
    ///
    /// # Errors
    /// Returns a dynamics error for invalid state or nonfinite arithmetic.
    pub fn load(&self, state: &RigidBody6Dof) -> Result<Option<AppliedLoad>, GearError> {
        let nonfinite = GearError::Dynamics(SimError::NonFiniteState);
        let kinematics = [state.pos_ned, state.vel_b, state.omega_b];
        if !kinematics.into_iter().flatten().all(f64::is_finite) {
            return Err(nonfinite);
        }
        let offset_ned = body_to_ned(state.quat_nb, self.offset_b).map_err(GearError::Dynamics)?;
        let anchor = [0.0, 0.0, self.ground_down_m];
        let below: [f64; 3] =
            std::array::from_fn(|i| anchor[i] - (state.pos_ned[i] + offset_ned[i]));
        let compression = dot(self.normal_ned, below);
        if !compression.is_finite() {
            return Err(nonfinite);
        }
        if compression <= 0.0 {
            return Ok(None);
        }

        let [p, q, r] = state.omega_b;
        let [x, y, z] = self.offset_b;
        let rotational_velocity = [q * z - r * y, r * x - p * z, p * y - q * x];
        let point_velocity_b = std::array::from_fn(|i| state.vel_b[i] + rotational_velocity[i]);
        let point_velocity_ned =
            body_to_ned(state.quat_nb, point_velocity_b).map_err(GearError::Dynamics)?;
        let closing_speed = -dot(self.normal_ned, point_velocity_ned);
        let reaction =
            self.stiffness_n_per_m * compression + self.damping_n_s_per_m * closing_speed;
        if !reaction.is_finite() {
            return Err(nonfinite);
        }
        if reaction <= 0.0 {
            return Ok(None);
        }

        let force_ned = self.normal_ned.map(|axis| reaction * axis);
        let force_b = ned_to_body(state.quat_nb, force_ned).map_err(GearError::Dynamics)?;
        Ok(Some(AppliedLoad {
            offset_b: self.offset_b,
            force_b,
            torque_b: [0.0; 3],
        }))
    }
}

fn dot(a: [f64; 3], b: [f64; 3]) -> f64 {
    a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
}

/// Combines simultaneous contact loads into one wrench at the body origin.
///
/// Contacts that carry no load add nothing, so an empty or fully clear set
/// yields zero force and moment.
///
/// # Errors
/// Returns the first contact error, or a dynamics error if the sum is nonfinite.
pub fn contact_wrench(
    contacts: &[GearContact],
    state: &RigidBody6Dof,
) -> Result<Wrench, GearError> {
    let loads = contacts
        .iter()
        .filter_map(|contact| contact.load(state).transpose())
        .collect::<Result<Vec<_>, _>>()?;
    sum_body_wrench(&loads).map_err(GearError::Dynamics)
}
