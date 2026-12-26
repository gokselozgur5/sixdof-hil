use sixdof_sensors::{quantize, QuantizeError};
use std::error::Error;

#[test]
fn half_steps_round_away_from_zero() {
    let out = quantize([0.25, -0.25, -0.75], [0.5; 3], [2; 3]).unwrap();
    assert_eq!(out.value, [0.5, -0.5, -1.0]);
    assert_eq!(out.saturated, [false; 3]);
}

#[test]
fn saturation_is_distinct_from_rounding() {
    let out = quantize([1.0, 1.3, -1.3], [0.5; 3], [2; 3]).unwrap();
    assert_eq!(out.value, [1.0, 1.0, -1.0]);
    assert_eq!(out.saturated, [false, true, true]);
}

#[test]
fn scale_and_limit_apply_per_axis() {
    let out = quantize([1.3, 1.3, 1.3], [0.5, 0.5, 1.0], [2, 4, 2]).unwrap();
    assert_eq!(out.value, [1.0, 1.5, 1.0]);
    assert_eq!(out.saturated, [true, false, false]);
}

#[test]
fn invalid_requests_return_typed_errors() {
    let error = |v: f64, s: f64| quantize([0.0, 0.0, v], [1.0, 1.0, s], [2; 3]).unwrap_err();
    for scale in [0.0, -0.5, f64::NAN, f64::INFINITY] {
        assert_eq!(error(1.0, scale), QuantizeError::InvalidScale);
    }
    for value in [f64::NAN, f64::INFINITY, f64::NEG_INFINITY] {
        assert_eq!(error(value, 1.0), QuantizeError::NonFiniteInput);
    }
    assert_eq!(error(f64::MAX, 1e308), QuantizeError::NonFiniteOutput);
    let boxed: Box<dyn Error> = Box::new(error(1.0, 0.0));
    assert!(!boxed.to_string().is_empty());
}

#[test]
fn overflowing_count_saturates_at_the_limit() {
    let out = quantize([f64::MAX, -f64::MAX, 0.0], [0.5; 3], [2; 3]).unwrap();
    assert_eq!(out.value, [1.0, -1.0, 0.0]);
    assert_eq!(out.saturated, [true, true, false]);
}
