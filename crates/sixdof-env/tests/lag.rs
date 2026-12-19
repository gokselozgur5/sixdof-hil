use sixdof_env::{ActuatorLag, LagError};

#[test]
fn settles_like_the_analytical_step_response() {
    let mut actuator = ActuatorLag::new(-1.0, [-2.0, 2.0], 100.0, 0.5).unwrap();
    let dt_ns = 125_000_000;
    for tick in 1..=16 {
        let actual = actuator.step(1.0, dt_ns).unwrap();
        let expected = 1.0 - 2.0 * (-0.25 * f64::from(tick)).exp();
        assert!((actual - expected).abs() < 1e-14);
    }
}

#[test]
fn preserves_small_exponential_steps() {
    let mut actuator = ActuatorLag::new(0.0, [0.0, 1.0], 1.0, 1e9).unwrap();
    let actual = actuator.step(1.0, 1).unwrap();
    assert!((actual - 1e-18).abs() < 1e-33);
}

#[test]
fn approaches_travel_bound_without_snapping() {
    let mut actuator = ActuatorLag::new(0.0, [-1.0, 1.0], 2.0, 0.01).unwrap();
    let dt_ns = 250_000_000;

    assert_eq!(actuator.step(100.0, dt_ns).unwrap(), 0.5);
    let actual = actuator.step(100.0, dt_ns).unwrap();
    let expected = 1.0 - 0.5 * (-25.0_f64).exp();
    assert!(actual < 1.0);
    assert!((actual - expected).abs() < 2.0 * f64::EPSILON);
}

#[test]
fn limits_slew_in_both_directions_and_reverses_at_saturation() {
    let mut actuator = ActuatorLag::new(0.0, [-1.0, 1.0], 2.0, 0.005).unwrap();
    let dt_ns = 250_000_000;

    for expected in [0.5, 1.0, 1.0] {
        assert_eq!(actuator.step(100.0, dt_ns).unwrap(), expected);
    }
    for expected in [0.5, 0.0, -0.5, -1.0, -1.0] {
        assert_eq!(actuator.step(-100.0, dt_ns).unwrap(), expected);
    }
    assert_eq!(actuator.step(100.0, dt_ns).unwrap(), -0.5);
}

#[test]
fn rejects_invalid_configuration() {
    for tau in [0.0, -1.0, f64::NAN, f64::INFINITY] {
        assert_eq!(
            ActuatorLag::new(0.0, [-1.0, 1.0], 1.0, tau).unwrap_err(),
            LagError::InvalidTimeConstant
        );
    }
    for (travel, slew) in [
        ([1.0, -1.0], 1.0),
        ([f64::NEG_INFINITY, 1.0], 1.0),
        ([-1.0, 1.0], 0.0),
        ([-1.0, 1.0], f64::NAN),
    ] {
        assert_eq!(
            ActuatorLag::new(0.0, travel, slew, 1.0).unwrap_err(),
            LagError::InvalidLimits
        );
    }
    for initial in [2.0, f64::NAN] {
        assert_eq!(
            ActuatorLag::new(initial, [-1.0, 1.0], 1.0, 1.0).unwrap_err(),
            LagError::InvalidInitialPosition
        );
    }
}

#[test]
fn invalid_commands_and_zero_duration_preserve_position() {
    let mut actuator = ActuatorLag::new(0.25, [-1.0, 1.0], 1.0, 1.0).unwrap();
    for command in [f64::NAN, f64::INFINITY, f64::NEG_INFINITY] {
        assert_eq!(
            actuator.step(command, 250_000_000),
            Err(LagError::NonFiniteCommand)
        );
        assert_eq!(actuator.position(), 0.25);
    }
    assert_eq!(actuator.step(1.0, 0), Ok(0.25));
    assert_eq!(actuator.position(), 0.25);
}

#[test]
fn preserves_a_small_step_across_an_overflowing_span() {
    let mut actuator =
        ActuatorLag::new(-f64::MAX, [-f64::MAX, f64::MAX], f64::MAX, 2_f64.powi(54)).unwrap();
    let expected = -f64::from_bits(f64::MAX.to_bits() - 1);
    assert_eq!(actuator.step(f64::MAX, 1_000_000_000), Ok(expected));
}
