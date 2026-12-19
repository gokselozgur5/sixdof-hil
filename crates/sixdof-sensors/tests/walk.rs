use sixdof_sensors::{IdealImuSample, ImuBiasWalk};

fn axes(sample: IdealImuSample) -> [f64; 6] {
    let [gx, gy, gz] = sample.angular_rate_b;
    let [ax, ay, az] = sample.specific_force_b;
    [gx, gy, gz, ax, ay, az]
}

#[test]
fn increment_variance_scales_with_elapsed_time() {
    const SAMPLES: usize = 65_536;
    let gyro = [0.01, 0.02, 0.03];
    let accel = [0.1, 0.2, 0.3];
    let measure = |seed, interval_ns| {
        let mut walk = ImuBiasWalk::new(seed, gyro, accel).unwrap();
        let mut previous = [0.0; 6];
        let (mut sums, mut squares) = ([0.0; 6], [0.0; 6]);
        for _ in 0..SAMPLES {
            let current = axes(walk.sample(interval_ns).unwrap());
            for axis in 0..6 {
                let increment = current[axis] - previous[axis];
                sums[axis] += increment;
                squares[axis] += increment * increment;
            }
            previous = current;
        }
        std::array::from_fn::<_, 6, _>(|axis| {
            (squares[axis] - sums[axis].powi(2) / SAMPLES as f64) / (SAMPLES - 1) as f64
        })
    };
    let short = measure(31, 2_500_000);
    let long = measure(32, 10_000_000);
    for (axis, density) in gyro.into_iter().chain(accel).enumerate() {
        let ratio = long[axis] / short[axis];
        println!(
            "axis {axis}, increments per interval {SAMPLES}, short {:.8e}, long {:.8e}, ratio {ratio:.6}",
            short[axis], long[axis]
        );
        assert!((short[axis] / (0.0025 * density.powi(2)) - 1.0).abs() < 0.04);
        assert!((long[axis] / (0.01 * density.powi(2)) - 1.0).abs() < 0.04);
        assert!((ratio / 4.0 - 1.0).abs() < 0.05);
    }
}

#[test]
fn reset_replays_distinct_noise_streams() {
    let seed = u64::MAX;
    let mut walk = ImuBiasWalk::new(seed, [1.0; 3], [1.0; 3]).unwrap();
    let mut white = sixdof_sensors::ImuWhiteNoise::new(seed, [1.0; 3], [1.0; 3]).unwrap();
    let mut previous = [0.0; 6];
    let expected: [_; 32] = std::array::from_fn(|_| {
        let sample = walk.sample(1_000_000_000).unwrap();
        let current = axes(sample);
        let white_draws = axes(white.sample(1_000_000_000).unwrap());
        for axis in 0..6 {
            let draw = current[axis] - previous[axis];
            for other in 0..axis {
                let other_draw = current[other] - previous[other];
                assert!((draw - other_draw).abs() > 1e-12);
            }
            for white_draw in white_draws {
                assert!((draw - white_draw).abs() > 1e-12);
            }
        }
        previous = current;
        sample
    });
    walk.reset();
    for sample in expected {
        assert_eq!(walk.sample(1_000_000_000).unwrap(), sample);
    }
}

#[test]
fn subsequent_samples_retain_the_previous_bias() {
    let mut short = ImuBiasWalk::new(7, [1.0; 3], [1.0; 3]).unwrap();
    let mut long = short.clone();
    let first_short = axes(short.sample(1_000_000_000).unwrap());
    let first_long = axes(long.sample(4_000_000_000).unwrap());
    let next_short = axes(short.sample(1_000_000_000).unwrap());
    let next_long = axes(long.sample(1_000_000_000).unwrap());
    for axis in 0..6 {
        let difference = first_long[axis] - first_short[axis];
        assert!(difference.abs() > 1e-12);
        assert!((next_long[axis] - next_short[axis] - difference).abs() < 1e-12);
    }
}

#[test]
fn invalid_coefficients_are_rejected_for_either_sensor() {
    use sixdof_sensors::BiasWalkError;

    for invalid in [-1.0, f64::NAN, f64::INFINITY, f64::NEG_INFINITY] {
        let bad = [0.0, invalid, 0.0];
        assert_eq!(
            ImuBiasWalk::new(0, bad, [0.0; 3]).unwrap_err(),
            BiasWalkError::InvalidDensity
        );
        assert_eq!(
            ImuBiasWalk::new(0, [0.0; 3], bad).unwrap_err(),
            BiasWalkError::InvalidDensity
        );
    }
}

#[test]
fn rejected_intervals_preserve_bias_and_both_streams() {
    use sixdof_sensors::BiasWalkError;

    let mut walk = ImuBiasWalk::new(0, [1.0, 0.0, 1.0], [f64::MAX, 0.0, 0.0]).unwrap();
    walk.sample(1).unwrap();
    let mut reference = walk.clone();
    assert_eq!(walk.sample(0), Err(BiasWalkError::ZeroInterval));
    assert_eq!(walk.sample(u64::MAX), Err(BiasWalkError::NonFiniteBias));
    let sample = walk.sample(1).unwrap();
    assert_eq!(sample, reference.sample(1).unwrap());
    assert_eq!(sample.angular_rate_b[1], 0.0);
    assert_eq!(sample.specific_force_b[1], 0.0);
    assert_eq!(sample.specific_force_b[2], 0.0);
}
