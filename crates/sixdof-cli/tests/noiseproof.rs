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
    let mut prefix = vec![0.0];
    prefix.extend_from_slice(trace);
    let baseline = prefix[1];
    let (mut sum, mut correction) = (0.0, 0.0);
    for (index, sample) in prefix[1..].iter_mut().enumerate() {
        if !sample.is_finite() {
            return Err(AllanError::NonFiniteSample(index));
        }
        let adjusted = (*sample - baseline) - correction;
        let next = sum + adjusted;
        correction = (next - sum) - adjusted;
        sum = next;
        *sample = sum;
    }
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
    Ok(variance.sqrt())
}

#[test]
fn analytic_trace_includes_the_last_overlapping_pair() {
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

fn cluster_time_s(cluster: usize, period_ns: u64) -> f64 {
    cluster as f64 * period_ns as f64 * 1e-9
}

fn fit_axis_slope(trace: &[f64], clusters: &[usize], period_ns: u64) -> Result<f64, AllanError> {
    let mut points = Vec::with_capacity(clusters.len());
    for &cluster in clusters {
        let deviation = overlapping_deviation(trace, cluster)?;
        if !(deviation > 0.0) {
            return Err(AllanError::NonFiniteDeviation(cluster));
        }
        points.push((cluster_time_s(cluster, period_ns).ln(), deviation.ln()));
    }
    Ok(log_log_slope(&points))
}

#[test]
fn fitted_slope_uses_cluster_times_from_the_sample_period() {
    let trace = [1.0, 2.0, 3.0, 6.0, 11.0, 18.0];
    let slope = fit_axis_slope(&trace, &[1, 2], INTERVAL_NS).unwrap();
    assert!(slope.is_finite());
    assert_eq!(cluster_time_s(1, INTERVAL_NS), 0.001);
    assert_eq!(cluster_time_s(2, INTERVAL_NS), 0.002);
}

#[derive(Debug, PartialEq)]
struct AxisSlope {
    axis: &'static str,
    slope: f64,
}

#[derive(Debug, PartialEq)]
struct NoiseReport {
    sample_period_ns: u64,
    seed: u64,
    cluster_times_s: Vec<f64>,
    slopes: Vec<AxisSlope>,
}

fn noise_report(
    seed: u64,
    period_ns: u64,
    clusters: &[usize],
    traces: &[(&'static str, Vec<f64>)],
) -> Result<NoiseReport, AllanError> {
    let mut slopes = Vec::with_capacity(traces.len());
    for (axis, trace) in traces {
        slopes.push(AxisSlope {
            axis,
            slope: fit_axis_slope(trace, clusters, period_ns)?,
        });
    }
    Ok(NoiseReport {
        sample_period_ns: period_ns,
        seed,
        cluster_times_s: clusters
            .iter()
            .map(|&cluster| cluster_time_s(cluster, period_ns))
            .collect(),
        slopes,
    })
}

#[test]
fn report_records_period_seed_clusters_and_fitted_slope() {
    let traces = [("gyro forward", vec![1.0, 2.0, 3.0, 6.0, 11.0, 18.0])];
    let report = noise_report(7, INTERVAL_NS, &[1, 2], &traces).unwrap();
    assert_eq!(report.sample_period_ns, INTERVAL_NS);
    assert_eq!(report.seed, 7);
    assert_eq!(report.cluster_times_s, [0.001, 0.002]);
    assert_eq!(report.slopes[0].axis, "gyro forward");
    assert!(report.slopes[0].slope.is_finite());
}

const AXES: [&str; 6] = [
    "gyro forward",
    "gyro right",
    "gyro down",
    "accelerometer forward",
    "accelerometer right",
    "accelerometer down",
];

fn collect_axes(
    sample_count: usize,
    mut sample: impl FnMut() -> sixdof_sensors::IdealImuSample,
) -> [(&'static str, Vec<f64>); 6] {
    let mut traces = AXES.map(|axis| (axis, Vec::with_capacity(sample_count)));
    for _ in 0..sample_count {
        let value = sample();
        let readings = value
            .angular_rate_b
            .into_iter()
            .chain(value.specific_force_b);
        for (trace, reading) in traces.iter_mut().zip(readings) {
            trace.1.push(reading);
        }
    }
    traces
}

#[test]
fn collected_axes_replay_the_same_seeded_white_noise() {
    let mut first = sixdof_sensors::ImuWhiteNoise::new(31, [0.01; 3], [0.1; 3]).unwrap();
    let mut second = sixdof_sensors::ImuWhiteNoise::new(31, [0.01; 3], [0.1; 3]).unwrap();
    let left = collect_axes(8, || first.sample(INTERVAL_NS).unwrap());
    let right = collect_axes(8, || second.sample(INTERVAL_NS).unwrap());
    assert_eq!(left, right);
    assert_eq!(left[0].0, "gyro forward");
    assert_eq!(left[5].0, "accelerometer down");
    assert_eq!(left[0].1.len(), 8);
}

const SAMPLE_COUNT: usize = 1_000_000;
const WHITE_SEED: u64 = 31;
const WHITE_CLUSTERS: [usize; 7] = [10, 20, 50, 100, 200, 500, 1_000];

fn white_noise_report() -> NoiseReport {
    let mut noise = sixdof_sensors::ImuWhiteNoise::new(WHITE_SEED, [0.01; 3], [0.1; 3]).unwrap();
    let traces = collect_axes(SAMPLE_COUNT, || {
        noise
            .sample(INTERVAL_NS)
            .unwrap_or_else(|error| panic!("white noise, seed {WHITE_SEED}: {error:?}"))
    });
    noise_report(WHITE_SEED, INTERVAL_NS, &WHITE_CLUSTERS, &traces).unwrap()
}

#[test]
fn white_noise_report_records_period_seed_clusters_and_axis_slopes() {
    let report = white_noise_report();
    println!("{report:?}");
    assert_eq!(report.sample_period_ns, INTERVAL_NS);
    assert_eq!(report.seed, WHITE_SEED);
    assert_eq!(
        report.cluster_times_s,
        WHITE_CLUSTERS.map(|cluster| cluster_time_s(cluster, INTERVAL_NS))
    );
    assert_eq!(report.slopes.len(), AXES.len());
    for (axis, slope) in AXES.into_iter().zip(&report.slopes) {
        assert_eq!(slope.axis, axis);
        assert!(
            (slope.slope + 0.5).abs() <= 0.025,
            "{axis} slope {}",
            slope.slope
        );
    }
}

const WALK_SEED: u64 = 32;
const WALK_CLUSTERS: [usize; 5] = [16, 32, 64, 128, 256];

fn bias_walk_report() -> NoiseReport {
    let mut walk = sixdof_sensors::ImuBiasWalk::new(WALK_SEED, [0.01; 3], [0.1; 3]).unwrap();
    let traces = collect_axes(SAMPLE_COUNT, || {
        walk.sample(INTERVAL_NS)
            .unwrap_or_else(|error| panic!("bias walk, seed {WALK_SEED}: {error:?}"))
    });
    noise_report(WALK_SEED, INTERVAL_NS, &WALK_CLUSTERS, &traces).unwrap()
}

#[test]
fn bias_walk_report_records_period_seed_clusters_and_axis_slopes() {
    let report = bias_walk_report();
    println!("{report:?}");
    assert_eq!(report.sample_period_ns, INTERVAL_NS);
    assert_eq!(report.seed, WALK_SEED);
    assert_eq!(
        report.cluster_times_s,
        WALK_CLUSTERS.map(|cluster| cluster_time_s(cluster, INTERVAL_NS))
    );
    assert_eq!(report.slopes.len(), AXES.len());
    for (axis, slope) in AXES.into_iter().zip(&report.slopes) {
        assert_eq!(slope.axis, axis);
        assert!(
            (slope.slope - 0.5).abs() <= 0.025,
            "{axis} slope {}",
            slope.slope
        );
    }
}

#[derive(Debug, PartialEq)]
enum NoiseFault {
    InsufficientLength {
        samples: usize,
        required: usize,
    },
    SlopeOutOfTolerance {
        axis: &'static str,
        interval_s: (f64, f64),
        slope: f64,
        expected: f64,
    },
}

fn audit_slopes(report: &NoiseReport, expected: f64) -> Result<(), NoiseFault> {
    let interval_s = (
        report.cluster_times_s[0],
        *report.cluster_times_s.last().unwrap(),
    );
    for slope in &report.slopes {
        if (slope.slope - expected).abs() > 0.05 * expected.abs() {
            return Err(NoiseFault::SlopeOutOfTolerance {
                axis: slope.axis,
                interval_s,
                slope: slope.slope,
                expected,
            });
        }
    }
    Ok(())
}

fn require_length(samples: usize, required: usize) -> Result<(), NoiseFault> {
    if samples < required {
        Err(NoiseFault::InsufficientLength { samples, required })
    } else {
        Ok(())
    }
}

#[test]
fn insufficient_trace_length_is_rejected() {
    assert_eq!(
        require_length(16, SAMPLE_COUNT),
        Err(NoiseFault::InsufficientLength {
            samples: 16,
            required: SAMPLE_COUNT,
        })
    );
    assert_eq!(require_length(SAMPLE_COUNT, SAMPLE_COUNT), Ok(()));
    let mut noise = sixdof_sensors::ImuWhiteNoise::new(WHITE_SEED, [0.01; 3], [0.1; 3]).unwrap();
    let traces = collect_axes(16, || noise.sample(INTERVAL_NS).unwrap());
    assert_eq!(
        require_length(traces[0].1.len(), SAMPLE_COUNT),
        Err(NoiseFault::InsufficientLength {
            samples: 16,
            required: SAMPLE_COUNT,
        })
    );
}

#[test]
fn tolerance_failure_includes_the_failing_fit_interval() {
    let traces = [("gyro forward", vec![1.0, 2.0, 3.0, 6.0, 11.0, 18.0])];
    let report = noise_report(7, INTERVAL_NS, &[1, 2], &traces).unwrap();
    let fault = audit_slopes(&report, -0.5).unwrap_err();
    assert_eq!(
        fault,
        NoiseFault::SlopeOutOfTolerance {
            axis: "gyro forward",
            interval_s: (0.001, 0.002),
            slope: report.slopes[0].slope,
            expected: -0.5,
        }
    );
}

#[test]
fn first_failing_axis_is_reported_before_later_axes() {
    let rising = vec![1.0, 2.0, 3.0, 6.0, 11.0, 18.0];
    let traces = [("gyro forward", rising.clone()), ("gyro right", rising)];
    let report = noise_report(7, INTERVAL_NS, &[1, 2], &traces).unwrap();
    match audit_slopes(&report, -0.5).unwrap_err() {
        NoiseFault::SlopeOutOfTolerance {
            axis, interval_s, ..
        } => {
            assert_eq!(axis, "gyro forward");
            assert_eq!(interval_s, (0.001, 0.002));
        }
        other => panic!("unexpected fault {other:?}"),
    }
}
