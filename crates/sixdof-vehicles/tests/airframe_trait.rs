use sixdof_dynamics::{RigidBody6Dof, SimClock, SimError, Wrench};
use sixdof_vehicles::{GearAirframe, GearContact, VehicleAirframe};

fn state(pos_ned: [f64; 3]) -> RigidBody6Dof {
    RigidBody6Dof {
        pos_ned,
        vel_b: [0.0; 3],
        quat_nb: [1.0, 0.0, 0.0, 0.0],
        omega_b: [0.0; 3],
    }
}

fn wrench<A: VehicleAirframe<Command = ()>>(
    airframe: &mut A,
    state: &RigidBody6Dof,
) -> Result<Wrench, SimError> {
    let clock = SimClock {
        tick: 0,
        time_ns: 0,
        dt_ns: 1_000_000,
    };
    airframe.compute_wrench(clock, state, ())
}

fn gear() -> GearAirframe {
    let contact = GearContact::new([1.0, 0.0, 0.0], 0.0, 100.0, 0.0).expect("valid contact");
    GearAirframe::new(vec![contact])
}

#[test]
fn offset_contact_produces_force_and_moment() {
    let result = wrench(&mut gear(), &state([0.0, 0.0, 0.25])).expect("finite state");
    assert_eq!(result.force_b, [0.0, 0.0, -25.0]);
    assert_eq!(result.torque_b, [0.0, 25.0, 0.0]);
}

#[test]
fn no_contacts_produce_a_zero_wrench() {
    let mut airframe = GearAirframe::new(Vec::new());
    let result = wrench(&mut airframe, &state([0.0, 0.0, 0.25])).expect("finite state");
    assert_eq!(result.force_b, [0.0; 3]);
    assert_eq!(result.torque_b, [0.0; 3]);
}

#[test]
fn non_finite_position_is_rejected() {
    let result = wrench(&mut gear(), &state([f64::NAN, 0.0, 0.25]));
    assert_eq!(result.err(), Some(SimError::NonFiniteState));
}

#[test]
fn degenerate_attitude_keeps_its_own_error() {
    let degenerate = RigidBody6Dof {
        quat_nb: [0.0; 4],
        ..state([0.0, 0.0, 0.25])
    };
    let result = wrench(&mut gear(), &degenerate);
    assert_eq!(result.err(), Some(SimError::QuaternionDegenerate));
}
