use sixdof_sensors::ImuWhiteNoise;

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
