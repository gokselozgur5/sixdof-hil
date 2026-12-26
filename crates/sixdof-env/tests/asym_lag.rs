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
