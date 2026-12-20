use sixdof_gnss_proto::baseline::{observe_baseline, AntennaObservation};

fn body_to_ned(q: [f64; 4], v: [f64; 3]) -> [f64; 3] {
    let [w, x, y, z] = q;
    let (xx, yy, zz) = (x * x, y * y, z * z);
    let (xy, xz, yz) = (x * y, x * z, y * z);
    let (wx, wy, wz) = (w * x, w * y, w * z);
    let rows = [
        [1.0 - 2.0 * (yy + zz), 2.0 * (xy - wz), 2.0 * (xz + wy)],
        [2.0 * (xy + wz), 1.0 - 2.0 * (xx + zz), 2.0 * (yz - wx)],
        [2.0 * (xz - wy), 2.0 * (yz + wx), 1.0 - 2.0 * (xx + yy)],
    ];
    rows.map(|[a, b, c]| a * v[0] + b * v[1] + c * v[2])
}

fn antenna(position_ned_m: [f64; 3], measurement_ns: u64, fix_ok: bool) -> AntennaObservation {
    AntennaObservation {
        position_ned_m,
        measurement_ns,
        fix_ok,
    }
}

#[test]
fn rigid_baseline_matches_recorded_attitudes() {
    let baseline_b = [1.25, 0.0, 0.0];
    let origin = [10.0, -4.0, -20.0];
    let half = std::f64::consts::FRAC_1_SQRT_2;
    for quat_nb in [
        [1.0, 0.0, 0.0, 0.0],
        [half, 0.0, 0.0, half],
        [half, 0.0, half, 0.0],
        [0.5, 0.5, 0.5, 0.5],
    ] {
        let expected = body_to_ned(quat_nb, baseline_b);
        let secondary = [
            origin[0] + expected[0],
            origin[1] + expected[1],
            origin[2] + expected[2],
        ];
        let observed =
            observe_baseline(antenna(origin, 2_000_000, true), antenna(secondary, 2_000_000, true))
                .unwrap();
        for (actual, want) in observed.vector_ned_m.into_iter().zip(expected) {
            assert!((actual - want).abs() < 1e-12, "{observed:?} != {expected:?}");
        }
        assert!((observed.length_m - 1.25).abs() < 1e-12, "{observed:?}");
        assert_eq!(observed.measurement_ns, 2_000_000);
    }
}
