use sixdof_env::{sum_body_wrench, AppliedLoad};
use sixdof_vehicles::tilted_load;
use std::f64::consts::FRAC_PI_2;

const RIGHT_OFFSET_B: [f64; 3] = [2.0, 3.0, 5.0];
const LEFT_OFFSET_B: [f64; 3] = [2.0, -3.0, 5.0];
const THRUST_N: f64 = 12.0;
const HALF_THRUST_N: f64 = THRUST_N * std::f64::consts::FRAC_1_SQRT_2;

fn reflect_center_plane(load: AppliedLoad) -> AppliedLoad {
    AppliedLoad {
        offset_b: [load.offset_b[0], -load.offset_b[1], load.offset_b[2]],
        force_b: [load.force_b[0], -load.force_b[1], load.force_b[2]],
        torque_b: [-load.torque_b[0], load.torque_b[1], -load.torque_b[2]],
    }
}

#[test]
fn hover_pair_is_the_center_plane_reflection() {
    let right = tilted_load(RIGHT_OFFSET_B, THRUST_N, 0.0).unwrap();
    let left = tilted_load(LEFT_OFFSET_B, THRUST_N, 0.0).unwrap();
    assert_eq!(
        right,
        AppliedLoad {
            offset_b: RIGHT_OFFSET_B,
            force_b: [0.0, 0.0, -THRUST_N],
            torque_b: [0.0; 3],
        }
    );
    assert_eq!(left, reflect_center_plane(right));
    assert_eq!(left.force_b, [0.0, 0.0, -THRUST_N]);
}

#[test]
fn tilted_pair_is_the_center_plane_reflection() {
    let fixtures = [
        (FRAC_PI_2 / 2.0, [HALF_THRUST_N, 0.0, -HALF_THRUST_N]),
        (FRAC_PI_2, [THRUST_N, 0.0, 0.0]),
    ];
    for (angle, force_b) in fixtures {
        let right = tilted_load(RIGHT_OFFSET_B, THRUST_N, angle).unwrap();
        let left = tilted_load(LEFT_OFFSET_B, THRUST_N, angle).unwrap();
        for (actual, expected) in right.force_b.into_iter().zip(force_b) {
            assert!((actual - expected).abs() < 1e-12);
        }
        assert_eq!(left, reflect_center_plane(right));
        for (actual, expected) in left.force_b.into_iter().zip(force_b) {
            assert!((actual - expected).abs() < 1e-12);
        }
    }
}

#[test]
fn mirrored_lateral_components_cancel() {
    for angle in [0.0, FRAC_PI_2 / 2.0, FRAC_PI_2] {
        let right = tilted_load(RIGHT_OFFSET_B, THRUST_N, angle).unwrap();
        let left = tilted_load(LEFT_OFFSET_B, THRUST_N, angle).unwrap();
        assert_eq!(right.force_b[1] + left.force_b[1], 0.0);
        let total = sum_body_wrench(&[right, left]).unwrap();
        assert_eq!(total.force_b[1], 0.0);
        assert_eq!(total.torque_b[0], 0.0);
        assert_eq!(total.torque_b[2], 0.0);
    }
}

#[test]
fn pair_moment_matches_the_independent_sum() {
    // Hover arm moments are [-36, 24, 0] and [36, 24, 0].
    // Cruise arm moments are [0, 60, -36] and [0, 60, 36].
    let fixtures = [
        (0.0, [0.0, 48.0, 0.0]),
        (FRAC_PI_2 / 2.0, [0.0, 14.0 * HALF_THRUST_N, 0.0]),
        (FRAC_PI_2, [0.0, 120.0, 0.0]),
    ];
    for (angle, expected_torque_b) in fixtures {
        let right = tilted_load(RIGHT_OFFSET_B, THRUST_N, angle).unwrap();
        let left = tilted_load(LEFT_OFFSET_B, THRUST_N, angle).unwrap();
        let total = sum_body_wrench(&[right, left]).unwrap();
        for (actual, expected) in total.torque_b.into_iter().zip(expected_torque_b) {
            assert!((actual - expected).abs() < 1e-12);
        }
    }
}
