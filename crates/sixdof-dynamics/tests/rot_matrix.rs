use sixdof_dynamics::{validate_rotation, RotationError};

#[test]
fn rejects_a_reflection() {
    let rows = [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, -1.0]];
    assert_eq!(validate_rotation(rows), Err(RotationError::Reflection));
}
