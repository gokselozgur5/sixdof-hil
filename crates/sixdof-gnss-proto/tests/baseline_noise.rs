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
