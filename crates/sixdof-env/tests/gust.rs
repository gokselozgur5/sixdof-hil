use sixdof_env::{DrydenGust, GustError};

const DT: u64 = 1_000_000_000;
const LENGTHS: [f64; 3] = [1.0, 2.0, 4.0];
const SIGMA: [f64; 3] = [1.0; 3];

#[test]
fn seeded_trace_matches_scalar_recurrences() {
    let mut filter = DrydenGust::new(DT, 2.0, LENGTHS, SIGMA, 0).unwrap();
    let signs = [
        [1.0, -1.0, -1.0],
        [1.0, -1.0, -1.0],
        [-1.0, 1.0, -1.0],
        [1.0, -1.0, 1.0],
    ];
    let expected = [
        [0.5, -0.4960112905708616, -0.4484869013402323],
        [1.0, -1.0489077065069914, -1.0998082679383585],
        [0.0, -0.096581302021731, -1.3845888070232417],
        [0.0, 0.0521577660418452, -0.5948759592693118],
    ];
    let mut previous = [0.0; 3];
    let mut older = [0.0; 3];
    let mut previous_input = [0.0; 3];
    let mut older_input = [0.0; 3];
    for (input, pinned) in signs.into_iter().zip(expected) {
        let gust = filter.step(DT).unwrap();
        for (i, ratio) in [1.0_f64, 0.5, 0.25].into_iter().enumerate() {
            let a = (1.0 - ratio) / (1.0 + ratio);
            let b = ratio / (1.0 + ratio);
            let scalar = if i == 0 {
                a * previous[i] + b / ratio.sqrt() * (input[i] + previous_input[i])
            } else {
                let s = 3.0_f64.sqrt();
                let c = (1.0 - s) * b;
                2.0 * a * previous[i] - a * a * older[i]
                    + b / (2.0 * ratio).sqrt()
                        * ((s + c) * input[i]
                            + (s * (1.0 - a) + 2.0 * c) * previous_input[i]
                            + (c - s * a) * older_input[i])
            };
            assert!((gust[i] - scalar).abs() < 1e-12);
            assert!((gust[i] - pinned[i]).abs() < 1e-12);
            older[i] = previous[i];
            previous[i] = scalar;
        }
        older_input = previous_input;
        previous_input = input;
    }
}

#[test]
fn changing_one_axis_preserves_other_axis_traces() {
    for changed in 0..3 {
        let mut lengths = LENGTHS;
        lengths[changed] *= 2.0;
        let mut baseline = DrydenGust::new(DT, 2.0, LENGTHS, SIGMA, 0).unwrap();
        let mut variant = DrydenGust::new(DT, 2.0, lengths, SIGMA, 0).unwrap();
        for tick in 0..8 {
            let expected = baseline.step(DT).unwrap();
            let actual = variant.step(DT).unwrap();
            for i in 0..3 {
                if i != changed {
                    assert_eq!(actual[i], expected[i]);
                } else if tick == 0 {
                    assert_ne!(actual[i], expected[i]);
                }
            }
        }
    }
}

#[test]
fn reset_and_rejected_steps_preserve_replay() {
    let mut filter = DrydenGust::new(DT, 2.0, LENGTHS, SIGMA, 0).unwrap();
    let trace = [(); 8].map(|()| filter.step(DT).unwrap());
    filter.reset(0);
    for expected in trace {
        for invalid in [0, DT + 1] {
            assert_eq!(filter.step(invalid), Err(GustError::InvalidTimeStep));
        }
        assert_eq!(filter.step(DT).unwrap(), expected);
    }
}

#[test]
fn rejects_invalid_physical_and_discrete_parameters() {
    assert_eq!(
        DrydenGust::new(0, 2.0, LENGTHS, SIGMA, 0).unwrap_err(),
        GustError::InvalidTimeStep
    );
    for (speed, lengths, sigma) in [
        (0.0, LENGTHS, SIGMA),
        (f64::NAN, LENGTHS, SIGMA),
        (2.0, [1.0, -1.0, 4.0], SIGMA),
        (2.0, [1.0, 2.0, f64::INFINITY], SIGMA),
        (2.0, LENGTHS, [-1.0, 1.0, 1.0]),
        (2.0, LENGTHS, [1.0, f64::NAN, 1.0]),
        (f64::MIN_POSITIVE, LENGTHS, SIGMA),
        (f64::MAX, LENGTHS, SIGMA),
    ] {
        assert_eq!(
            DrydenGust::new(DT, speed, lengths, sigma, 0).unwrap_err(),
            GustError::InvalidParameters
        );
    }
}

#[test]
fn zero_intensity_produces_zero_gust() {
    let mut filter = DrydenGust::new(DT, 2.0, LENGTHS, [0.0; 3], u64::MAX).unwrap();
    for _ in 0..8 {
        assert_eq!(filter.step(DT).unwrap(), [0.0; 3]);
    }
}
