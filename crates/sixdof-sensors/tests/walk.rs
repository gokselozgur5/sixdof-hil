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
