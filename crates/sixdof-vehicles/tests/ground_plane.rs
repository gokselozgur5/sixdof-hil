use sixdof_dynamics::RigidBody6Dof;
use sixdof_vehicles::{GearContact, GearError};

const LEVEL: RigidBody6Dof = RigidBody6Dof {
    pos_ned: [0.0; 3],
    vel_b: [0.0; 3],
    quat_nb: [1.0, 0.0, 0.0, 0.0],
    omega_b: [0.0; 3],
};

fn level_gear() -> GearContact {
    GearContact::new([0.0; 3], 0.0, 100.0, 4.0).unwrap()
}

#[test]
fn degenerate_or_nonfinite_normal_is_rejected() {
    assert_eq!(
        level_gear().with_normal([0.0; 3]),
        Err(GearError::DegenerateNormal)
    );
    for bad in [f64::NAN, f64::INFINITY] {
        assert_eq!(
            level_gear().with_normal([0.0, bad, -1.0]),
            Err(GearError::NonFiniteParameter)
        );
    }
}

#[test]
fn normal_length_does_not_scale_the_load() {
    let state = RigidBody6Dof {
        pos_ned: [0.0, 0.0, 0.25],
        ..LEVEL
    };
    for length in [f64::from_bits(1), 1.0, f64::MAX] {
        let gear = level_gear().with_normal([0.0, 0.0, -length]).unwrap();
        let load = gear.load(&state).unwrap().unwrap();
        assert_eq!(load.force_b, [0.0, 0.0, -25.0]);
    }
}
