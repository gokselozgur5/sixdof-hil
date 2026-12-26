use sixdof_env::{ActuatorLag, LagError};

const SECOND_NS: u64 = 1_000_000_000;

fn asymmetric(rise_s: f64, fall_s: f64) -> Result<ActuatorLag, LagError> {
    ActuatorLag::with_rise_fall(0.0, [-1.0, 1.0], 100.0, rise_s, fall_s)
}

#[test]
fn step_up_then_down_uses_each_constant() {
    let mut lag = asymmetric(1.0, 0.25).unwrap();
    let decay = (-1.0_f64).exp();

    let up = lag.step(1.0, SECOND_NS).unwrap();
    assert!((up - (1.0 - decay)).abs() < 1e-12);

    let down = lag.step(-1.0, SECOND_NS / 4).unwrap();
    assert!((down - (-1.0 + (up + 1.0) * decay)).abs() < 1e-12);
}

#[test]
fn equal_constants_match_the_single_constant_model() {
    let mut pair = asymmetric(0.3, 0.3).unwrap();
    let mut single = ActuatorLag::new(0.0, [-1.0, 1.0], 100.0, 0.3).unwrap();
    for command in [1.0, 1.0, -1.0, 0.2, 5.0, -5.0, 0.0] {
        let expected = single.step(command, SECOND_NS / 8).unwrap();
        let actual = pair.step(command, SECOND_NS / 8).unwrap();
        assert_eq!(actual.to_bits(), expected.to_bits());
    }
}

#[test]
fn reversal_at_a_travel_limit_uses_the_falling_constant() {
    let mut lag = asymmetric(1.0, 0.25).unwrap();
    assert_eq!(lag.step(5.0, 100 * SECOND_NS), Ok(1.0));
    assert_eq!(lag.step(5.0, SECOND_NS), Ok(1.0));

    let down = lag.step(-5.0, SECOND_NS / 4).unwrap();
    assert!((down - (-1.0 + 2.0 * (-1.0_f64).exp())).abs() < 1e-12);
}

#[test]
fn rejects_invalid_constants_on_either_side() {
    for bad in [0.0, -1.0, f64::NAN, f64::INFINITY] {
        for (rise_s, fall_s) in [(bad, 1.0), (1.0, bad)] {
            let error = asymmetric(rise_s, fall_s).unwrap_err();
            assert_eq!(error, LagError::InvalidTimeConstant);
        }
    }
}
