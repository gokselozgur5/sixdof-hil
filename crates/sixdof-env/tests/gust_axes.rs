use sixdof_env::{DrydenGust, GustError};

const DT: u64 = 1_000_000_000;
const LENGTHS: [f64; 3] = [1.0, 2.0, 4.0];
const SIGMA: [f64; 3] = [1.0; 3];
// Scalar Dryden recurrence for seed-zero draws (+--), (+--), (-+-).
const TRACE: [[f64; 3]; 3] = [
    [0.5, -0.4960112905708616, -0.4484869013402323],
    [1.0, -1.0489077065069914, -1.0998082679383585],
    [0.0, -0.096581302021731, -1.3845888070232417],
];

#[test]
fn disabling_each_axis_preserves_the_other_axis_traces() {
    for disabled in 0..3 {
        let mut sigma = SIGMA;
        sigma[disabled] = 0.0;
        let mut enabled = DrydenGust::new(DT, 2.0, LENGTHS, SIGMA, 0).unwrap();
        let mut muted = DrydenGust::new(DT, 2.0, LENGTHS, sigma, 0).unwrap();
        for (tick, expected) in TRACE.into_iter().enumerate() {
            let full = enabled.step(DT).unwrap();
            let reduced = muted.step(DT).unwrap();
            for axis in 0..3 {
                assert!((full[axis] - expected[axis]).abs() < 1e-12);
                if axis == disabled {
                    assert_eq!(reduced[axis], 0.0, "axis {axis}, tick {tick}");
                } else {
                    let (actual, expected) = (reduced[axis].to_bits(), full[axis].to_bits());
                    assert_eq!(actual, expected, "axis {axis}, tick {tick}");
                }
            }
        }
    }
}

#[test]
fn rejected_step_leaves_the_seeded_draws_available() {
    let mut control = DrydenGust::new(DT, 2.0, LENGTHS, SIGMA, 0).unwrap();
    let mut tested = control.clone();
    assert_eq!(tested.step(DT).unwrap(), control.step(DT).unwrap());
    assert_eq!(tested.step(DT + 1), Err(GustError::InvalidTimeStep));
    for expected in &TRACE[1..] {
        let actual = tested.step(DT).unwrap();
        let expected_bits = control.step(DT).unwrap().map(f64::to_bits);
        assert_eq!(actual.map(f64::to_bits), expected_bits);
        for (value, pinned) in actual.into_iter().zip(expected) {
            assert!((value - pinned).abs() < 1e-12);
        }
    }
}
