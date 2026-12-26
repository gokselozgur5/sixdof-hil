use std::error::Error;

use sixdof_dynamics::{quaternion_from_rotation, RotationError};

fn recover(rows: [[f64; 3]; 3]) -> Result<[f64; 4], Box<dyn Error>> {
    Ok(quaternion_from_rotation(rows)?)
}

#[test]
fn reflection_propagates_into_boxed_error() {
    let rows = [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, -1.0]];
    let error = recover(rows).unwrap_err();
    assert_eq!(
        error.downcast_ref::<RotationError>(),
        Some(&RotationError::Reflection)
    );
}

#[test]
fn every_variant_has_its_own_sentence() {
    let variants = [
        RotationError::NonFinite,
        RotationError::NotOrthonormal,
        RotationError::Reflection,
    ];
    let messages = variants.map(|variant| {
        let boxed: Box<dyn Error> = variant.into();
        boxed.to_string()
    });
    for (index, message) in messages.iter().enumerate() {
        assert!(!message.is_empty());
        assert_ne!(*message, format!("{:?}", variants[index]));
        assert!(!messages[index + 1..].contains(message));
    }
}
