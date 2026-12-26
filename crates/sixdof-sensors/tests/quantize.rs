use sixdof_sensors::quantize;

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
