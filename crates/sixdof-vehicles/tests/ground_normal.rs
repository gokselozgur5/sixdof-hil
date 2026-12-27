use sixdof_dynamics::RigidBody6Dof;
use sixdof_vehicles::{GearContact, GearError};

fn level_gear() -> GearContact {
    GearContact::new([0.0; 3], 0.0, 100.0, 4.0).unwrap()
}

#[test]
fn downward_or_horizontal_normal_is_rejected() {
    // In the last two rows the down component rounds to zero only after scaling.
    let just_underflowing = [2.0, 0.0, -f64::from_bits(1)];
    let underflowing = [f64::MAX, 0.0, -f64::from_bits(1)];
    let rejected = [
        [0.0, 0.0, 1.0],
        [1.0, 0.0, 0.0],
        just_underflowing,
        underflowing,
    ];
    for normal in rejected {
        assert_eq!(
            level_gear().with_normal(normal),
            Err(GearError::NonUpwardNormal),
            "{normal:?}"
        );
    }
}

#[test]
fn inclined_upward_normal_is_accepted() {
    assert!(level_gear().with_normal([0.0, 0.6, -0.8]).is_ok());
}

#[test]
fn zero_and_nonfinite_normals_keep_their_own_errors() {
    assert_eq!(
        level_gear().with_normal([0.0; 3]),
        Err(GearError::DegenerateNormal)
    );
    assert_eq!(
        level_gear().with_normal([0.0, f64::INFINITY, 1.0]),
        Err(GearError::NonFiniteParameter)
    );
}

#[test]
fn rejected_normal_leaves_the_original_contact_usable() {
    let gear = level_gear();
    let state = RigidBody6Dof {
        pos_ned: [0.0, 0.0, 0.25],
        vel_b: [0.0; 3],
        quat_nb: [1.0, 0.0, 0.0, 0.0],
        omega_b: [0.0; 3],
    };
    assert!(gear.with_normal([0.0, 0.0, 1.0]).is_err());
    let load = gear.load(&state).unwrap().unwrap();
    assert_eq!(load.force_b, [0.0, 0.0, -25.0]);
}

#[test]
fn a_nearly_vertical_plane_is_accepted_without_a_slope_limit() {
    let state = RigidBody6Dof {
        pos_ned: [-0.25, 0.0, 100.0],
        vel_b: [0.0; 3],
        quat_nb: [1.0, 0.0, 0.0, 0.0],
        omega_b: [0.0; 3],
    };
    for down in [-1e-200, -f64::from_bits(1)] {
        let gear = level_gear().with_normal([1.0, 0.0, down]).unwrap();
        let load = gear.load(&state).unwrap().unwrap();
        assert_eq!(load.force_b, [25.0, 0.0, 25.0 * down], "{down:?}");
    }
}
