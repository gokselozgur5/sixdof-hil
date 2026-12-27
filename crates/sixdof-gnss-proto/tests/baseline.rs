use sixdof_gnss_proto::baseline::{observe_baseline, AntennaObservation, BaselineError};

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
        let observed = observe_baseline(
            antenna(origin, 2_000_000, true),
            antenna(secondary, 2_000_000, true),
        )
        .unwrap();
        for (actual, want) in observed.vector_ned_m.into_iter().zip(expected) {
            assert!(
                (actual - want).abs() < 1e-12,
                "{observed:?} != {expected:?}"
            );
        }
        assert!((observed.length_m - 1.25).abs() < 1e-12, "{observed:?}");
        assert_eq!(observed.measurement_ns, 2_000_000);
    }
}

#[test]
fn missing_fix_or_epoch_mismatch_is_flagged() {
    let primary = antenna([10.0, -4.0, -20.0], 2_000_000, true);
    let secondary = antenna([11.25, -4.0, -20.0], 2_000_000, true);
    assert!(observe_baseline(primary, secondary).is_ok());

    let missing_primary = antenna(primary.position_ned_m, primary.measurement_ns, false);
    let missing_secondary = antenna(secondary.position_ned_m, secondary.measurement_ns, false);
    assert_eq!(
        observe_baseline(missing_primary, secondary),
        Err(BaselineError::MissingFix)
    );
    assert_eq!(
        observe_baseline(primary, missing_secondary),
        Err(BaselineError::MissingFix)
    );

    let later = antenna(secondary.position_ned_m, 2_000_001, true);
    assert_eq!(
        observe_baseline(primary, later),
        Err(BaselineError::EpochMismatch)
    );
    assert_eq!(
        observe_baseline(later, primary),
        Err(BaselineError::EpochMismatch)
    );
}

#[test]
fn length_does_not_underflow_or_overflow() {
    let cases = [([3e-200, 4e-200, 0.0], 5e-200), ([1e200, 0.0, 0.0], 1e200)];
    let lengths = cases.map(|(secondary, _)| {
        observe_baseline(antenna([0.0; 3], 0, true), antenna(secondary, 0, true))
            .map(|observed| observed.length_m)
    });
    for (actual, (_, expected)) in lengths.into_iter().zip(cases) {
        assert!(
            matches!(actual, Ok(length) if ((length - expected) / expected).abs() < 1e-12),
            "{lengths:?}"
        );
    }
}

#[test]
fn non_finite_position_or_length_is_refused() {
    let max = f64::MAX;
    let refused = Err(BaselineError::NonFinitePosition);
    let cases = [
        ([0.0; 3], [f64::NAN, 0.0, 0.0], refused),
        ([-max, 0.0, 0.0], [max, 0.0, 0.0], refused),
        ([0.0; 3], [max; 3], refused),
        ([0.0; 3], [0.0, 0.0, max], Ok(max)),
    ];
    let actual = cases.map(|(primary, secondary, _)| {
        observe_baseline(antenna(primary, 0, true), antenna(secondary, 0, true))
            .map(|observed| observed.length_m)
    });
    assert_eq!(actual, cases.map(|(_, _, expected)| expected));
}
