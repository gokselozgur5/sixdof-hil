use std::error::Error;

use sixdof_env::{WindProfile, WindProfileError};

fn build() -> Result<(), Box<dyn Error>> {
    WindProfile::new(&[])?;
    Ok(())
}

#[test]
fn empty_table_propagates_into_boxed_error() {
    let error = build().unwrap_err();
    assert_eq!(
        error.downcast_ref::<WindProfileError>(),
        Some(&WindProfileError::EmptyTable)
    );
}

#[test]
fn every_variant_has_its_own_sentence() {
    let variants = [
        WindProfileError::NonFiniteInput,
        WindProfileError::EmptyTable,
        WindProfileError::NonIncreasingHeights,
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
