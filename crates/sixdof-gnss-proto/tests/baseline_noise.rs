use sixdof_gnss_proto::baseline::{observe_baseline, AntennaObservation};

const EPOCH_NS: u64 = 2_000_000;
const PRIMARY: [f64; 3] = [10.0, -4.0, -20.0];
const SECONDARY: [f64; 3] = [11.25, -4.0, -20.0];

fn antenna(position_ned_m: [f64; 3]) -> AntennaObservation {
    AntennaObservation {
        position_ned_m,
        measurement_ns: EPOCH_NS,
        fix_ok: true,
    }
}

fn add(position_ned_m: [f64; 3], delta_ned_m: [f64; 3]) -> [f64; 3] {
    [
        position_ned_m[0] + delta_ned_m[0],
        position_ned_m[1] + delta_ned_m[1],
        position_ned_m[2] + delta_ned_m[2],
    ]
}

fn relative(primary: [f64; 3], secondary: [f64; 3]) -> [f64; 3] {
    [
        secondary[0] - primary[0],
        secondary[1] - primary[1],
        secondary[2] - primary[2],
    ]
}

#[test]
fn common_translation_preserves_the_relative_vector() {
    let expected = relative(PRIMARY, SECONDARY);
    let shift = [0.40, -0.15, 0.08];
    let observed = observe_baseline(antenna(add(PRIMARY, shift)), antenna(add(SECONDARY, shift)))
        .unwrap()
        .vector_ned_m;
    for (actual, want) in observed.into_iter().zip(expected) {
        assert!((actual - want).abs() < 1e-12, "{shift:?} {observed:?}");
    }
}

fn rms(samples: &[f64]) -> f64 {
    (samples.iter().map(|sample| sample * sample).sum::<f64>() / samples.len() as f64).sqrt()
}

#[test]
fn independent_components_report_baseline_scatter() {
    let expected = relative(PRIMARY, SECONDARY);
    let delta = 0.02;
    for axis in 0..3 {
        let mut residuals = [0.0; 2];
        for (index, error) in [0.0, delta].into_iter().enumerate() {
            let mut secondary = SECONDARY;
            secondary[axis] += error;
            let observed = observe_baseline(antenna(PRIMARY), antenna(secondary))
                .unwrap()
                .vector_ned_m;
            residuals[index] = observed[axis] - expected[axis];
            for other in 0..3 {
                if other != axis {
                    assert!((observed[other] - expected[other]).abs() < 1e-12);
                }
            }
        }
        let contribution = rms(&residuals);
        let independent = rms(&[0.0, delta]);
        assert!(
            (contribution - independent).abs() < 1e-12,
            "axis={axis} contribution={contribution} independent={independent}"
        );
    }
}
