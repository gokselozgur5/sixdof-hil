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

/// Rotates the level scene about the point where the ground crosses the down axis.
///
/// `rows` and `quat_nb` describe the same rotation, and `height_m` is the body
/// origin above the ground before it.
fn rotated(
    rows: [[f64; 3]; 3],
    quat_nb: [f64; 4],
    height_m: f64,
    damping: f64,
) -> (GearContact, RigidBody6Dof) {
    let turn = |v: [f64; 3]| rows.map(|row| row[0] * v[0] + row[1] * v[1] + row[2] * v[2]);
    let gear = GearContact::new([2.0, 1.0, 0.5], 4.0, 800.0, damping)
        .unwrap()
        .with_normal(turn([0.0, 0.0, -1.0]))
        .unwrap();
    let [x, y, down] = turn([3.0, 2.0, -height_m]);
    let state = RigidBody6Dof {
        pos_ned: [x, y, 4.0 + down],
        vel_b: [1.0, 2.0, 3.0],
        quat_nb,
        omega_b: [0.5, -0.25, 1.0],
    };
    (gear, state)
}

/// Rolls the level scene about a north-pointing line in the ground plane.
fn rolled(height_m: f64, damping: f64) -> (GearContact, RigidBody6Dof) {
    let (sin, cos) = (0.6, 0.8);
    let rows = [[1.0, 0.0, 0.0], [0.0, cos, -sin], [0.0, sin, cos]];
    // Half of the roll angle whose sine is 0.6 and cosine is 0.8.
    let quat_nb = [0.9_f64.sqrt(), 0.1_f64.sqrt(), 0.0, 0.0];
    rotated(rows, quat_nb, height_m, damping)
}

fn assert_near(actual: [f64; 3], expected: [f64; 3]) {
    for (a, e) in actual.into_iter().zip(expected) {
        assert!((a - e).abs() < 1e-9, "{actual:?} != {expected:?}");
    }
}

#[test]
fn rotated_fixture_keeps_the_level_depth_and_normal_load() {
    // The point sits 0.5 m below the origin, so it penetrates by 0.125 m.
    let (gear, state) = rolled(0.375, 0.0);
    let load = gear.load(&state).unwrap().unwrap();
    assert_near(load.force_b, [0.0, 0.0, -0.125 * 800.0]);
    assert_eq!(load.offset_b, [2.0, 1.0, 0.5]);

    // Point velocity down is 3 + (p*y - q*x) = 4 m/s, so damping adds 80 N.
    let (gear, state) = rolled(0.375, 20.0);
    let load = gear.load(&state).unwrap().unwrap();
    assert_near(load.force_b, [0.0, 0.0, -180.0]);
}

#[test]
fn point_clear_of_the_inclined_plane_has_no_reaction() {
    let (gear, state) = rolled(0.625, 20.0);
    assert_eq!(gear.load(&state), Ok(None));
}

/// Checks the level scene's loads and clearance after one rotation.
fn assert_level_loads(rows: [[f64; 3]; 3], quat_nb: [f64; 4], pos_ned: [f64; 3]) {
    for (damping, force_down) in [(0.0, -100.0), (20.0, -180.0)] {
        let (gear, state) = rotated(rows, quat_nb, 0.375, damping);
        assert_near(state.pos_ned, pos_ned);
        let load = gear.load(&state).unwrap().unwrap();
        assert_near(load.force_b, [0.0, 0.0, force_down]);
    }
    let (gear, state) = rotated(rows, quat_nb, 0.625, 20.0);
    assert_eq!(gear.load(&state), Ok(None));
}

#[test]
fn pitched_plane_keeps_the_level_loads() {
    // Sine 0.6 and cosine 0.8 about east; the normal is [-0.6, 0, -0.8].
    let rows = [[0.8, 0.0, 0.6], [0.0, 1.0, 0.0], [-0.6, 0.0, 0.8]];
    let quat_nb = [0.9_f64.sqrt(), 0.0, 0.1_f64.sqrt(), 0.0];
    assert_level_loads(rows, quat_nb, [2.175, 2.0, 1.9]);
}

#[test]
fn plane_turned_about_all_three_axes_keeps_the_level_loads() {
    // 60 degrees about (1, 1, 1); the normal is [-2/3, 1/3, -2/3].
    let (one, two) = (1.0 / 3.0, 2.0 / 3.0);
    let rows = [[two, -one, two], [two, two, -one], [-one, two, two]];
    let quat_nb = [3.0, 1.0, 1.0, 1.0].map(|part| part / 12.0_f64.sqrt());
    assert_level_loads(rows, quat_nb, [13.0 / 12.0, 83.0 / 24.0, 49.0 / 12.0]);
}
