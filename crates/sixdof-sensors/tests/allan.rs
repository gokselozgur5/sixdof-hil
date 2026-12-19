#![forbid(unsafe_code)]
#[derive(Debug, PartialEq, Eq)]
enum AllanError {
    InvalidCluster(usize),
    NonFiniteSample(usize),
    NonFiniteDeviation(usize),
}

fn overlapping_deviation(trace: &[f64], cluster: usize) -> Result<f64, AllanError> {
    if cluster == 0 || cluster > trace.len() / 2 {
        return Err(AllanError::InvalidCluster(cluster));
    }

    let mut prefix = Vec::with_capacity(trace.len() + 1);
    prefix.push(0.0);
    prefix.extend_from_slice(trace);
    accumulate_prefix(&mut prefix)?;
    Ok(overlapping_variance(&prefix, cluster)?.sqrt())
}

fn accumulate_prefix(prefix: &mut [f64]) -> Result<(), AllanError> {
    let baseline = prefix[1];
    let (mut sum, mut correction) = (0.0, 0.0);
    for (index, sample) in prefix[1..].iter_mut().enumerate() {
        if !sample.is_finite() {
            return Err(AllanError::NonFiniteSample(index));
        }
        // Centering removes the constant offset. Compensation limits summation error.
        let adjusted = (*sample - baseline) - correction;
        let next = sum + adjusted;
        correction = (next - sum) - adjusted;
        sum = next;
        *sample = sum;
    }
    Ok(())
}

fn overlapping_variance(prefix: &[f64], cluster: usize) -> Result<f64, AllanError> {
    let pairs = prefix.len() - 2 * cluster;
    let squares: f64 = (0..pairs)
        .map(|start| {
            let left = prefix[start + cluster] - prefix[start];
            let right = prefix[start + 2 * cluster] - prefix[start + cluster];
            ((right - left) / cluster as f64).powi(2)
        })
        .sum();
    let variance = squares / (2.0 * pairs as f64);
    if !variance.is_finite() {
        return Err(AllanError::NonFiniteDeviation(cluster));
    }
    Ok(variance)
}

#[test]
fn analytic_trace_includes_the_last_overlapping_pair() {
    // Cluster means differ by 3 and 6, giving variance (9 + 36) / (2 * 2).
    let deviation = overlapping_deviation(&[1.0, 2.0, 3.0, 6.0, 11.0], 2).unwrap();
    assert!((deviation - 11.25_f64.sqrt()).abs() < 1e-12);
}

fn log_log_slope(points: &[(f64, f64)]) -> f64 {
    let count = points.len() as f64;
    let mean_x = points.iter().map(|p| p.0).sum::<f64>() / count;
    let mean_y = points.iter().map(|p| p.1).sum::<f64>() / count;
    let covariance = points
        .iter()
        .map(|&(x, y)| (x - mean_x) * (y - mean_y))
        .sum::<f64>();
    let variance = points
        .iter()
        .map(|&(x, _)| (x - mean_x).powi(2))
        .sum::<f64>();
    covariance / variance
}

#[test]
fn slope_fit_recovers_a_power_law() {
    let points = [0.01_f64, 0.03, 0.1, 1.0].map(|tau| (tau.ln(), (2.0 / tau.sqrt()).ln()));
    assert!((log_log_slope(&points) + 0.5).abs() < 1e-12);
}

#[test]
fn invalid_clusters_and_nonfinite_samples_are_reported() {
    for cluster in [0, 3, usize::MAX] {
        assert_eq!(
            overlapping_deviation(&[0.0; 4], cluster),
            Err(AllanError::InvalidCluster(cluster))
        );
    }
    assert_eq!(
        overlapping_deviation(&[1.0, f64::NAN, f64::INFINITY, 2.0], 1),
        Err(AllanError::NonFiniteSample(1))
    );
    assert_eq!(overlapping_deviation(&[1.0; 4], 2), Ok(0.0));
}

const INTERVAL_NS: u64 = 1_000_000;

fn assert_slope(context: &str, trace: &[f64], clusters: &[usize], expected: f64) {
    let points: Vec<_> = clusters
        .iter()
        .map(|&cluster| {
            let deviation = overlapping_deviation(trace, cluster)
                .unwrap_or_else(|error| panic!("{context}, cluster {cluster}: {error:?}"));
            assert!(
                deviation > 0.0,
                "{context}, cluster {cluster}: zero deviation"
            );
            (
                (cluster as f64 * INTERVAL_NS as f64 * 1e-9).ln(),
                deviation.ln(),
            )
        })
        .collect();
    let slope = log_log_slope(&points);
    let report = format!("{context}, {} samples at {INTERVAL_NS} ns, cluster sizes {clusters:?}, slope {slope:.6}, expected {expected:+.2}", trace.len());
    println!("{report}");
    assert!(
        (slope - expected).abs() <= 0.05 * expected.abs(),
        "{report}"
    );
}

#[test]
#[should_panic(expected = "constant trace, cluster 1: zero deviation")]
fn zero_deviation_is_rejected_before_taking_the_log() {
    assert_slope("constant trace", &[2.0; 4], &[1, 2], -0.5);
}

fn measure_stream<E: std::fmt::Debug>(
    name: &str,
    seed: u64,
    mut sample: impl FnMut(u64) -> Result<sixdof_sensors::IdealImuSample, E>,
    clusters: &[usize],
    expected: f64,
) {
    const SAMPLE_COUNT: usize = 1_000_000;
    let axes = ["gyro forward", "accelerometer forward"];
    let mut traces = axes.map(|_| Vec::with_capacity(SAMPLE_COUNT));
    let mut previous_ns = 0;
    for index in 1..=SAMPLE_COUNT {
        let timestamp_ns = index as u64 * INTERVAL_NS;
        let value = sample(timestamp_ns - previous_ns).unwrap_or_else(|error| {
            panic!("{name}, seed {seed}, sample {index} at {timestamp_ns} ns: {error:?}")
        });
        traces[0].push(value.angular_rate_b[0]);
        traces[1].push(value.specific_force_b[0]);
        previous_ns = timestamp_ns;
    }
    for (axis, trace) in axes.into_iter().zip(traces) {
        assert_slope(
            &format!("{name}, seed {seed}, {axis}"),
            &trace,
            clusters,
            expected,
        );
    }
}

#[test]
fn white_noise_has_negative_half_slope() {
    const SEED: u64 = 31;
    // At 1 ms per sample, the fit spans 10 ms through 1 s.
    let clusters = [10, 20, 50, 100, 200, 500, 1_000];
    let mut noise = sixdof_sensors::ImuWhiteNoise::new(SEED, [0.01; 3], [0.1; 3]).unwrap();
    measure_stream("white noise", SEED, |dt| noise.sample(dt), &clusters, -0.5);
}

#[test]
fn bias_walk_has_positive_half_slope() {
    const SEED: u64 = 32;
    // Fit 16 through 256 ms. The lower bound limits discrete-time effects.
    // The upper bound leaves thousands of disjoint cluster spans in the trace.
    let clusters = [16, 32, 64, 128, 256];
    let mut walk = sixdof_sensors::ImuBiasWalk::new(SEED, [0.01; 3], [0.1; 3]).unwrap();
    measure_stream("bias walk", SEED, |dt| walk.sample(dt), &clusters, 0.5);
}

#[cfg(not(debug_assertions))]
#[test]
fn bias_walk_matches_long_time_asymptote() {
    // Run with `cargo test --release -p sixdof-sensors --test allan bias_walk_matches_long_time_asymptote -- --nocapture`.
    const SAMPLE_COUNT: usize = 4_000_000;
    const SEEDS: std::ops::Range<u32> = 32..48;
    let clusters = [100_000, 200_000, 400_000, 600_000, 800_000, 1_000_000];
    let mut variance_sums = [0.0; 6];
    for seed in SEEDS {
        let mut walk =
            sixdof_sensors::ImuBiasWalk::new(u64::from(seed), [1.0; 3], [1.0; 3]).unwrap();
        let mut traces: [Vec<_>; 6] = std::array::from_fn(|_| vec![0.0; SAMPLE_COUNT + 1]);
        for index in 1..=SAMPLE_COUNT {
            let sample = walk.sample(INTERVAL_NS).unwrap_or_else(|error| {
                panic!("bias walk, seed {seed}, sample {index}: {error:?}")
            });
            let axes = sample
                .angular_rate_b
                .into_iter()
                .chain(sample.specific_force_b);
            for (trace, value) in traces.iter_mut().zip(axes) {
                trace[index] = value;
            }
        }
        for (axis, mut trace) in traces.into_iter().enumerate() {
            accumulate_prefix(&mut trace)
                .unwrap_or_else(|error| panic!("seed {seed}, axis {axis}: {error:?}"));
            for (sum, cluster) in variance_sums.iter_mut().zip(clusters) {
                *sum += overlapping_variance(&trace, cluster).unwrap_or_else(|error| {
                    panic!("seed {seed}, axis {axis}, cluster {cluster}: {error:?}")
                });
            }
        }
    }

    let path_count = SEEDS.len();
    let pooled = std::array::from_fn::<_, 6, _>(|index| {
        let tau = clusters[index] as f64 * INTERVAL_NS as f64 * 1e-9;
        (tau, (variance_sums[index] / (6 * path_count) as f64).sqrt())
    });
    let slope = log_log_slope(&pooled.map(|(tau, deviation)| (tau.ln(), deviation.ln())));
    let scales = pooled.map(|(tau, deviation)| deviation / (tau / 3.0).sqrt());
    let scale = scales.iter().sum::<f64>() / clusters.len() as f64;
    let report = format!("{path_count} paths of {SAMPLE_COUNT} samples at {INTERVAL_NS} ns, 100 to 1000 s clusters, slope {slope:.6}, mean scale relative to sqrt(tau/3) {scale:.6}");
    println!("{report}");
    assert!((slope - 0.5).abs() <= 0.025, "{report}");
    assert!((scale - 1.0).abs() <= 0.05, "{report}");
}
