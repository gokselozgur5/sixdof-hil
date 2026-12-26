use sixdof_dynamics::{body_to_ned, quaternion_from_rotation, validate_rotation, RotationError};

#[test]
fn rejects_a_reflection() {
    let rows = [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, -1.0]];
    assert_eq!(validate_rotation(rows), Err(RotationError::Reflection));
}

#[test]
fn rejects_scaled_skewed_and_overflowing_frames() {
    for (row, column, value) in [(0, 0, 1.001), (0, 1, 0.001), (2, 2, f64::MAX)] {
        let mut rows = [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]];
        rows[row][column] = value;
        assert_eq!(validate_rotation(rows), Err(RotationError::NotOrthonormal));
    }
}

#[test]
fn rejects_nonfinite_entries() {
    for value in [f64::NAN, f64::INFINITY] {
        let mut rows = [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]];
        rows[1][2] = value;
        assert_eq!(validate_rotation(rows), Err(RotationError::NonFinite));
    }
}

fn rows_of(quat: [f64; 4]) -> [[f64; 3]; 3] {
    let columns = [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]]
        .map(|axis| body_to_ned(quat, axis).unwrap());
    std::array::from_fn(|row| columns.map(|column| column[row]))
}

fn assert_recovers(rows: [[f64; 3]; 3], expected: [f64; 4]) {
    let quat = quaternion_from_rotation(rows).unwrap();
    for (actual, wanted) in quat.into_iter().zip(expected) {
        assert!((actual - wanted).abs() <= 1e-12, "{quat:?} vs {expected:?}");
    }
    let rebuilt = rows_of(quat);
    for (a, b) in rebuilt.iter().flatten().zip(rows.iter().flatten()) {
        assert!((a - b).abs() <= 1e-12, "{rebuilt:?} vs {rows:?}");
    }
}

#[test]
fn recovers_a_half_turn_about_a_mixed_axis() {
    let half = std::f64::consts::FRAC_1_SQRT_2;
    let rows = [[0.0, 1.0, 0.0], [1.0, 0.0, 0.0], [0.0, 0.0, -1.0]];
    assert_recovers(rows, [0.0, half, half, 0.0]);
}

#[test]
fn rounding_noise_in_the_scalar_does_not_choose_the_sign() {
    let unit = [0.0, 0.6, -0.8, 0.0];
    let mut rows = rows_of(unit);
    rows[2][1] -= f64::EPSILON;
    assert_recovers(rows, unit);
}

#[test]
fn round_trips_general_bases_with_every_dominant_component() {
    let norm = 30.0_f64.sqrt();
    for quat in [
        [4.0, -1.0, 2.0, -3.0],
        [1.0, 4.0, -3.0, 2.0],
        [2.0, -3.0, 4.0, 1.0],
        [3.0, 2.0, -1.0, 4.0],
    ] {
        let unit = quat.map(|component| component / norm);
        assert_recovers(rows_of(unit), unit);
    }
}

#[test]
fn conversion_returns_the_validation_error() {
    let rows = [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, -1.0]];
    assert_eq!(
        quaternion_from_rotation(rows),
        Err(RotationError::Reflection)
    );
}
