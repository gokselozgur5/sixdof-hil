use sixdof_dynamics::{body_to_ned, ned_to_body};

const IDENTITY: [f64; 4] = [1.0, 0.0, 0.0, 0.0];
const FORWARD: [f64; 3] = [1.0, 0.0, 0.0];
const RIGHT: [f64; 3] = [0.0, 1.0, 0.0];
const DOWN: [f64; 3] = [0.0, 0.0, 1.0];
const HALF_SQRT: f64 = std::f64::consts::FRAC_1_SQRT_2;
const YAW_EAST: [f64; 4] = [HALF_SQRT, 0.0, 0.0, HALF_SQRT];

fn assert_vector(actual: [f64; 3], expected: [f64; 3]) {
    for (a, b) in actual.into_iter().zip(expected) {
        assert!((a - b).abs() <= 1e-12, "{actual:?} vs {expected:?}");
    }
}

#[test]
fn identity_preserves_the_basis_in_both_directions() {
    for basis in [FORWARD, RIGHT, DOWN] {
        assert_eq!(body_to_ned(IDENTITY, basis).unwrap(), basis);
        assert_eq!(ned_to_body(IDENTITY, basis).unwrap(), basis);
    }
}

#[test]
fn positive_yaw_maps_forward_east_and_right_south() {
    assert_vector(body_to_ned(YAW_EAST, FORWARD).unwrap(), RIGHT);
    assert_vector(body_to_ned(YAW_EAST, RIGHT).unwrap(), [-1.0, 0.0, 0.0]);
    assert_vector(body_to_ned(YAW_EAST, DOWN).unwrap(), DOWN);
}
