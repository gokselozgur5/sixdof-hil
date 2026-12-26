//! Every environment error has its own readable message and boxes as an error.

use std::error::Error;

use sixdof_env::{
    AirPropertiesError, EcefError, EcefRatesError, FieldError, GeodeticError, LocalVectorError,
    LongitudeError, NedError, SomiglianaError,
};

/// Walk the variants through `next` and check each boxed message.
fn check<E: Error + Copy + 'static>(first: E, next: fn(E) -> Option<E>) {
    let mut seen: Vec<String> = Vec::new();
    for variant in std::iter::successors(Some(first), |&v| next(v)) {
        let boxed: Box<dyn Error> = Box::new(variant);
        let message = boxed.to_string();
        assert!(!message.is_empty(), "{variant:?}");
        assert_ne!(message, format!("{variant:?}"));
        assert!(!seen.contains(&message), "shared message: {message}");
        seen.push(message);
    }
}

#[test]
fn air_properties_error_messages_are_distinct() {
    check(AirPropertiesError::InvalidTemperature, |v| match v {
        AirPropertiesError::InvalidTemperature => Some(AirPropertiesError::InvalidPressure),
        AirPropertiesError::InvalidPressure => Some(AirPropertiesError::UnrepresentableOutput),
        AirPropertiesError::UnrepresentableOutput => None,
    });
}

#[test]
fn ecef_error_messages_are_distinct() {
    check(EcefError::NonFiniteInput, |v| match v {
        EcefError::NonFiniteInput => Some(EcefError::InvalidLatitude),
        EcefError::InvalidLatitude => Some(EcefError::UnrepresentableOutput),
        EcefError::UnrepresentableOutput => None,
    });
}

#[test]
fn ecef_rates_error_messages_are_distinct() {
    check(EcefRatesError::NonFiniteInput, |v| match v {
        EcefRatesError::NonFiniteInput => Some(EcefRatesError::InvalidLatitude),
        EcefRatesError::InvalidLatitude => Some(EcefRatesError::UnrepresentableOutput),
        EcefRatesError::UnrepresentableOutput => None,
    });
}

#[test]
fn field_error_messages_are_distinct() {
    check(FieldError::NonFiniteInput, |v| match v {
        FieldError::NonFiniteInput => Some(FieldError::InvalidLatitude),
        FieldError::InvalidLatitude => Some(FieldError::UnavailableEpoch),
        FieldError::UnavailableEpoch => Some(FieldError::UnrepresentableOutput),
        FieldError::UnrepresentableOutput => None,
    });
}

#[test]
fn geodetic_error_messages_are_distinct() {
    check(GeodeticError::NonFiniteInput, |v| match v {
        GeodeticError::NonFiniteInput => Some(GeodeticError::EarthCenter),
        GeodeticError::EarthCenter => Some(GeodeticError::DeepInterior),
        GeodeticError::DeepInterior => Some(GeodeticError::NoConvergence),
        GeodeticError::NoConvergence => Some(GeodeticError::UnrepresentableOutput),
        GeodeticError::UnrepresentableOutput => None,
    });
}

#[test]
fn longitude_error_messages_are_distinct() {
    check(LongitudeError::NonFiniteInput, |v| match v {
        LongitudeError::NonFiniteInput => Some(LongitudeError::LengthMismatch),
        LongitudeError::LengthMismatch => Some(LongitudeError::UnrepresentableOutput),
        LongitudeError::UnrepresentableOutput => None,
    });
}

#[test]
fn ned_error_messages_are_distinct() {
    check(NedError::NonFiniteInput, |v| match v {
        NedError::NonFiniteInput => Some(NedError::InvalidLatitude),
        NedError::InvalidLatitude => Some(NedError::UnrepresentableOutput),
        NedError::UnrepresentableOutput => None,
    });
}

#[test]
fn somigliana_error_messages_are_distinct() {
    check(SomiglianaError::NonFiniteInput, |v| match v {
        SomiglianaError::NonFiniteInput => Some(SomiglianaError::InvalidLatitude),
        SomiglianaError::InvalidLatitude => None,
    });
}

#[test]
fn local_vector_error_messages_are_distinct() {
    check(LocalVectorError::NonFiniteInput, |v| match v {
        LocalVectorError::NonFiniteInput => Some(LocalVectorError::UnrepresentableOutput),
        LocalVectorError::UnrepresentableOutput => None,
    });
}
