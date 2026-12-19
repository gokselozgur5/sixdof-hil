use sixdof_dynamics::{MassProperties, RigidBody6Dof, Wrench};

const REST: RigidBody6Dof = RigidBody6Dof {
    pos_ned: [0.0; 3],
    vel_b: [0.0; 3],
    quat_nb: [1.0, 0.0, 0.0, 0.0],
    omega_b: [0.0; 3],
};

const ZERO_WRENCH: Wrench = Wrench {
    force_b: [0.0; 3],
    torque_b: [0.0; 3],
};

fn mass() -> MassProperties {
    MassProperties::new(2.0, [[2.0, 0.0, 0.0], [0.0, 3.0, 0.0], [0.0, 0.0, 4.0]]).unwrap()
}

#[test]
fn applied_force_accelerates_along_body_axis() {
    let wrench = Wrench {
        force_b: [4.0, 0.0, 0.0],
        ..ZERO_WRENCH
    };
    let rates = REST.derivative(&mass(), wrench, [0.0; 3]).unwrap();
    assert_eq!(rates.vel_dot_b, [2.0, 0.0, 0.0]);
}

#[test]
fn rotating_axes_couple_velocity_and_attitude_rates() {
    let state = RigidBody6Dof {
        vel_b: [1.0, 0.0, 0.0],
        omega_b: [0.0, 0.0, 2.0],
        ..REST
    };
    let rates = state.derivative(&mass(), ZERO_WRENCH, [0.0; 3]).unwrap();
    assert_eq!(rates.pos_dot_ned, [1.0, 0.0, 0.0]);
    assert_eq!(rates.vel_dot_b, [0.0, -2.0, 0.0]);
    assert_eq!(rates.quat_dot_nb, [0.0, 0.0, 0.0, 1.0]);
}

#[test]
fn asymmetric_inertia_couples_torque_free_angular_rates() {
    let state = RigidBody6Dof {
        omega_b: [1.0, 1.0, 0.0],
        ..REST
    };
    let rates = state.derivative(&mass(), ZERO_WRENCH, [0.0; 3]).unwrap();
    assert_eq!(rates.omega_dot_b, [0.0, 0.0, -0.25]);
}
