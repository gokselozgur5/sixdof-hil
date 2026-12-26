use sixdof_dynamics::{validate_rotation, RotationError};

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
