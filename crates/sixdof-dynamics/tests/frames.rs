use sixdof_dynamics::{body_to_ned, hamilton_product, ned_to_body, normalize_quaternion, SimError};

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

#[test]
fn inverse_and_quaternion_sign_agree_for_a_mixed_attitude() {
    let attitude = [0.5, -0.5, 0.5, 0.5];
    let body = [1.0, -2.0, 3.0];
    let ned = body_to_ned(attitude, body).unwrap();
    assert_vector(
        body_to_ned(attitude.map(|component| -component), body).unwrap(),
        ned,
    );
    assert_vector(ned_to_body(attitude, ned).unwrap(), body);
}

#[test]
fn hamilton_product_applies_the_right_hand_rotation_first() {
    let roll = [HALF_SQRT, HALF_SQRT, 0.0, 0.0];
    let yaw_after_roll = hamilton_product(YAW_EAST, roll).unwrap();
    let roll_after_yaw = hamilton_product(roll, YAW_EAST).unwrap();
    assert_vector(body_to_ned(yaw_after_roll, FORWARD).unwrap(), RIGHT);
    assert_vector(body_to_ned(roll_after_yaw, FORWARD).unwrap(), DOWN);
    assert_eq!(
        hamilton_product([2.0, 0.0, 0.0, 0.0], [0.0, 3.0, 0.0, 0.0]),
        Ok([0.0, 6.0, 0.0, 0.0])
    );
}

#[test]
fn normalization_accepts_subnormal_and_maximum_scale() {
    for scale in [f64::from_bits(1), f64::MAX] {
        let normalized = normalize_quaternion([scale, 0.0, 0.0, scale]).unwrap();
        for (actual, expected) in normalized.into_iter().zip(YAW_EAST) {
            assert!((actual - expected).abs() <= 1e-12);
        }
    }
}

#[test]
fn invalid_quaternions_return_distinct_errors() {
    let zero = [0.0; 4];
    let invalid = [1.0, f64::NAN, 0.0, 0.0];
    assert_eq!(
        normalize_quaternion(zero),
        Err(SimError::QuaternionDegenerate)
    );
    assert_eq!(normalize_quaternion(invalid), Err(SimError::NonFiniteState));
    assert_eq!(
        body_to_ned(zero, FORWARD),
        Err(SimError::QuaternionDegenerate)
    );
    assert_eq!(ned_to_body(invalid, FORWARD), Err(SimError::NonFiniteState));
    assert_eq!(
        hamilton_product(zero, IDENTITY),
        Err(SimError::QuaternionDegenerate)
    );
}

#[test]
fn hamilton_product_rejects_unreliable_subnormal_scales() {
    let smallest_subnormal = f64::from_bits(1);
    let normal = 2.0_f64.powi(-537);
    let products = [
        hamilton_product(
            [smallest_subnormal, smallest_subnormal, 0.0, 0.0],
            [1.0, 0.0, 0.5, 0.5],
        ),
        hamilton_product(
            [normal, normal, 0.0, 0.0],
            [normal, 0.0, normal / 2.0, normal / 2.0],
        ),
    ];
    assert_eq!(products, [Err(SimError::QuaternionDegenerate); 2]);
}

#[test]
fn hamilton_product_rejects_overflow() {
    assert_eq!(
        hamilton_product([f64::MAX, 0.0, 0.0, 0.0], [2.0, 0.0, 0.0, 0.0]),
        Err(SimError::NonFiniteState)
    );
}

#[test]
fn rotation_preserves_representable_subnormal_components() {
    let s = f64::from_bits(1);
    let attitude = [0.0, 1.0, 1.0, 1.0];
    let vector = [-2.0 * s, s, s];
    let expected = [2.0 * s, -s, -s];
    assert_eq!(
        [body_to_ned(attitude, vector), ned_to_body(attitude, vector)],
        [Ok(expected); 2]
    );
}

#[test]
fn rotations_reject_nonfinite_vectors() {
    assert_eq!(
        body_to_ned(YAW_EAST, [f64::NAN, 0.0, 0.0]),
        Err(SimError::NonFiniteState)
    );
    assert_eq!(
        ned_to_body(YAW_EAST, [0.0, f64::INFINITY, 0.0]),
        Err(SimError::NonFiniteState)
    );
}
