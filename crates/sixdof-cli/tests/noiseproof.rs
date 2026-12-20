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
