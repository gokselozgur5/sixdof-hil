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

    let baseline = trace[0];
    let mut prefix = Vec::with_capacity(trace.len() + 1);
    prefix.push(0.0);
    let (mut sum, mut correction) = (0.0, 0.0);
    for (index, &sample) in trace.iter().enumerate() {
        if !sample.is_finite() {
            return Err(AllanError::NonFiniteSample(index));
        }
        // Centering removes the constant offset. Compensation limits summation error.
        let adjusted = (sample - baseline) - correction;
        let next = sum + adjusted;
        correction = (next - sum) - adjusted;
        sum = next;
        prefix.push(sum);
    }

    let pairs = trace.len() - 2 * cluster + 1;
    let squares: f64 = (0..pairs)
        .map(|start| {
            let left = prefix[start + cluster] - prefix[start];
            let right = prefix[start + 2 * cluster] - prefix[start + cluster];
            ((right - left) / cluster as f64).powi(2)
        })
        .sum();
    let deviation = (squares / (2.0 * pairs as f64)).sqrt();
    if !deviation.is_finite() {
        return Err(AllanError::NonFiniteDeviation(cluster));
    }
    Ok(deviation)
}

#[test]
fn analytic_trace_includes_the_last_overlapping_pair() {
    // Cluster means differ by 3 and 6, giving variance (9 + 36) / (2 * 2).
    let deviation = overlapping_deviation(&[1.0, 2.0, 3.0, 6.0, 11.0], 2).unwrap();
    assert!((deviation - 11.25_f64.sqrt()).abs() < 1e-12);
}
