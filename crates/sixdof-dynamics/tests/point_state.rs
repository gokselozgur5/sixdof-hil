use std::f64::consts::FRAC_1_SQRT_2;

use sixdof_dynamics::{MassProperties, RigidBody6Dof, Wrench};

const SPIN: RigidBody6Dof = RigidBody6Dof {
    pos_ned: [0.0; 3],
    vel_b: [0.0; 3],
    quat_nb: [FRAC_1_SQRT_2, 0.0, 0.0, FRAC_1_SQRT_2],
    omega_b: [0.0, 0.0, 3.0],
};

fn mass() -> MassProperties {
    MassProperties::new(2.0, [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]]).unwrap()
}

fn assert_close(actual: [f64; 3], expected: [f64; 3]) {
    for (actual, expected) in actual.into_iter().zip(expected) {
        assert!((actual - expected).abs() < 1e-12, "{actual} != {expected}");
    }
}

#[test]
fn uniform_spin_matches_circular_motion_at_a_quarter_turn() {
    let wrench = Wrench {
        force_b: [0.0; 3],
        torque_b: [0.0; 3],
    };
    let rates = SPIN.derivative(&mass(), wrench, [0.0; 3]).unwrap();
    let point = SPIN.point_state(&rates, [2.0, 0.0, 0.0]).unwrap();

    assert_close(point.vel_ned, [-6.0, 0.0, 0.0]);
    assert_close(point.accel_ned, [0.0, -18.0, 0.0]);
}

#[test]
fn accelerating_spin_combines_center_tangential_and_radial_accelerations() {
    let state = RigidBody6Dof {
        vel_b: [1.0, 0.0, 0.0],
        ..SPIN
    };
    let wrench = Wrench {
        force_b: [8.0, 0.0, 0.0],
        torque_b: [0.0, 0.0, 5.0],
    };
    let rates = state.derivative(&mass(), wrench, [0.0; 3]).unwrap();
    let point = state.point_state(&rates, [2.0, 0.0, 0.0]).unwrap();

    assert_close(point.vel_ned, [-6.0, 1.0, 0.0]);
    assert_close(point.accel_ned, [-10.0, -14.0, 0.0]);
}
