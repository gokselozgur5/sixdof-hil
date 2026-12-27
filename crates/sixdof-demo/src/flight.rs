use crate::DemoError::{self, Air, Dynamics, Wind};
use sixdof_dynamics::{MassProperties, RigidBody6Dof, SimClock, SimError, Wrench};
use sixdof_env::{air_density, isa_atmosphere, relative_air_velocity};
use sixdof_env::{uniform_gravity_force, WindProfile};

/// An unpowered, uncontrolled body with drag only: no lift, thrust, controller or torque.
/// The attitude therefore keeps its initial value and the inertia tensor has no effect.
pub struct DragBody {
    mass: MassProperties,
    drag_area_m2: f64,
}

impl DragBody {
    /// `drag_area_m2` is the drag coefficient times the reference area.
    pub fn new(mass_kg: f64, drag_area_m2: f64) -> Result<Self, DemoError> {
        let unit = [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]];
        let mass = MassProperties::new(mass_kg, unit).map_err(Dynamics)?;
        if !drag_area_m2.is_finite() || drag_area_m2 <= 0.0 {
            return Err(Dynamics(SimError::NonFiniteState));
        }
        Ok(Self { mass, drag_area_m2 })
    }
}

/// Advances one tick and returns the NED wind used. Errors change neither state nor clock.
pub fn step_drag_body(
    state: &mut RigidBody6Dof,
    clock: &mut SimClock,
    body: &DragBody,
    wind: &WindProfile<'_>,
    ground_altitude_m: f64,
) -> Result<[f64; 3], DemoError> {
    let height_m = -state.pos_ned[2];
    let wind_ned = wind.sample_ned(height_m).map_err(Wind)?;
    let air = isa_atmosphere(ground_altitude_m + height_m).map_err(Dynamics)?;
    let density = air_density(air.ok_or(DemoError::OutsideAtmosphere)?).map_err(Air)?;
    let air_b = relative_air_velocity(state.vel_b, wind_ned, state.quat_nb).map_err(Dynamics)?;
    let speed = air_b[0].hypot(air_b[1]).hypot(air_b[2]);
    // Drag per unit of air-relative velocity, in kg/s.
    let drag = density * body.drag_area_m2 * speed;
    if drag / body.mass.mass() * (clock.dt_ns as f64 * 1e-9) > 1.0 {
        return Err(DemoError::StepTooCoarse);
    }
    let weight_b = uniform_gravity_force(&body.mass, state.quat_nb).map_err(Dynamics)?;
    let wrench = Wrench {
        force_b: std::array::from_fn(|i| weight_b[i] - 0.5 * drag * air_b[i]),
        torque_b: [0.0; 3],
    };
    state
        .step(clock, &body.mass, wrench, [0.0; 3])
        .map_err(Dynamics)?;
    Ok(wind_ned)
}
