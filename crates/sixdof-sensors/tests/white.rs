use sixdof_sensors::{ImuWhiteNoise, WhiteNoiseError};

#[test]
fn variance_matches_density_at_two_sample_rates() {
    const SAMPLES: usize = 65_536;
    let gyro = [0.01, 0.02, 0.03];
    let accel = [0.1, 0.2, 0.3];
    let measure = |seed, interval_ns| {
        let mut noise = ImuWhiteNoise::new(seed, gyro, accel).unwrap();
        let (mut sums, mut squares) = ([0.0; 6], [0.0; 6]);
        for _ in 0..SAMPLES {
            let sample = noise.sample(interval_ns).unwrap();
            let axes = sample
                .angular_rate_b
                .into_iter()
                .chain(sample.specific_force_b);
            for (axis, value) in axes.enumerate() {
                sums[axis] += value;
                squares[axis] += value * value;
            }
        }
        std::array::from_fn::<_, 6, _>(|axis| {
            (squares[axis] - sums[axis].powi(2) / SAMPLES as f64) / (SAMPLES - 1) as f64
        })
    };
    let at_100_hz = measure(31, 10_000_000);
    let at_400_hz = measure(32, 2_500_000);
    for (axis, density) in gyro.into_iter().chain(accel).enumerate() {
        let slow = at_100_hz[axis];
        let fast = at_400_hz[axis];
        let ratio = fast / slow;
        println!(
            "axis {axis}, samples per rate {SAMPLES}, variance at 100 Hz {slow:.8e}, at 400 Hz {fast:.8e}, ratio {ratio:.6}"
        );
        // Gaussian variance estimates have relative standard error near 0.55%.
        assert!((slow / (100.0 * density.powi(2)) - 1.0).abs() < 0.04);
        assert!((fast / (400.0 * density.powi(2)) - 1.0).abs() < 0.04);
        assert!((ratio / 4.0 - 1.0).abs() < 0.05);
    }
}

#[test]
fn equal_seeds_repeat_and_zero_densities_disable_noise() {
    let mut first = ImuWhiteNoise::new(0, [0.1, 0.0, 0.3], [0.4; 3]).unwrap();
    let mut second = ImuWhiteNoise::new(0, [0.1, 0.0, 0.3], [0.4; 3]).unwrap();
    let mut disabled = ImuWhiteNoise::new(0, [0.0; 3], [0.0; 3]).unwrap();
    for interval in [1, 2_500_000, 10_000_000, 1_000_000_000, u64::MAX] {
        let sample = first.sample(interval).unwrap();
        assert_eq!(sample, second.sample(interval).unwrap());
        assert_eq!(sample.angular_rate_b[1], 0.0);
        let zero = disabled.sample(interval).unwrap();
        assert_eq!(zero.angular_rate_b, [0.0; 3]);
        assert_eq!(zero.specific_force_b, [0.0; 3]);
    }
}

#[test]
fn invalid_densities_are_rejected_for_both_sensors() {
    for invalid in [-1.0, f64::NAN, f64::INFINITY, f64::NEG_INFINITY] {
        let bad = [0.0, invalid, 0.0];
        assert_eq!(
            ImuWhiteNoise::new(0, bad, [0.0; 3]).unwrap_err(),
            WhiteNoiseError::InvalidDensity
        );
        assert_eq!(
            ImuWhiteNoise::new(0, [0.0; 3], bad).unwrap_err(),
            WhiteNoiseError::InvalidDensity
        );
    }
}

#[test]
fn sampling_errors_leave_the_next_draw_unchanged() {
    let mut noise = ImuWhiteNoise::new(0, [f64::MAX; 3], [f64::MAX; 3]).unwrap();
    let mut reference = noise.clone();
    assert_eq!(noise.sample(0), Err(WhiteNoiseError::ZeroInterval));
    assert_eq!(noise.sample(1), Err(WhiteNoiseError::NonFiniteNoise));
    assert_eq!(
        noise.sample(u64::MAX).unwrap(),
        reference.sample(u64::MAX).unwrap()
    );
}
