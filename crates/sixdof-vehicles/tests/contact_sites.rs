use sixdof_dynamics::{RigidBody6Dof, SimError, Wrench};
use sixdof_vehicles::{contact_wrench, GearContact, GearError};

const LEVEL: RigidBody6Dof = RigidBody6Dof {
    pos_ned: [0.0; 3],
    vel_b: [0.0; 3],
    quat_nb: [1.0, 0.0, 0.0, 0.0],
    omega_b: [0.0; 3],
};
const FRONT: [f64; 3] = [1.0, 0.0, 0.2];
const RIGHT: [f64; 3] = [-0.5, 0.866, 0.2];
const LEFT: [f64; 3] = [-0.5, -0.866, 0.2];

fn contacts(offsets: [[f64; 3]; 3]) -> [GearContact; 3] {
    offsets.map(|offset| GearContact::new(offset, 0.1, 100.0, 0.0).unwrap())
}

fn assert_wrench(actual: Wrench, force: [f64; 3], moment: [f64; 3]) {
    let pairs = actual.force_b.into_iter().chain(actual.torque_b);
    for (got, want) in pairs.zip(force.into_iter().chain(moment)) {
        assert!((got - want).abs() <= 1e-9, "{actual:?}");
    }
}

#[test]
fn three_loaded_contacts_balance_moments() {
    let wrench = contact_wrench(&contacts([FRONT, RIGHT, LEFT]), &LEVEL).unwrap();
    assert_wrench(wrench, [0.0, 0.0, -30.0], [0.0; 3]);
}

#[test]
fn cleared_contact_drops_its_own_arm_from_any_slot() {
    let raised = [1.0, 0.0, 0.05];
    for offsets in [
        [raised, RIGHT, LEFT],
        [RIGHT, raised, LEFT],
        [RIGHT, LEFT, raised],
    ] {
        let wrench = contact_wrench(&contacts(offsets), &LEVEL).unwrap();
        assert_wrench(wrench, [0.0, 0.0, -20.0], [0.0, -10.0, 0.0]);
    }
}

#[test]
fn invalid_state_is_a_dynamics_error() {
    let state = RigidBody6Dof {
        vel_b: [f64::NAN, 0.0, 0.0],
        ..LEVEL
    };
    assert_eq!(
        contact_wrench(&contacts([FRONT, RIGHT, LEFT]), &state),
        Err(GearError::Dynamics(SimError::NonFiniteState))
    );
}
