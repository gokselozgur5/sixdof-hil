use sixdof_env::{
    geodetic_jacobian, geodetic_rates_to_ecef, geodetic_to_ecef, EcefRatesError,
};

fn centered(lat: f64, lon: f64, height: f64, step: [f64; 3]) -> [f64; 3] {
    let plus = geodetic_to_ecef(lat + step[0], lon + step[1], height + step[2]).unwrap();
    let minus = geodetic_to_ecef(lat - step[0], lon - step[1], height - step[2]).unwrap();
    [
        (plus[0] - minus[0]) / 2.0,
        (plus[1] - minus[1]) / 2.0,
        (plus[2] - minus[2]) / 2.0,
    ]
}

#[test]
fn analytic_derivatives_match_centered_differences() {
    let steps = [[1.0e-5, 0.0, 0.0], [0.0, 1.0e-5, 0.0], [0.0, 0.0, 1.0e-2]];
    for [lat, lon, height] in [[10.0, 20.0, 100.0], [80.0, -45.0, 250.0]] {
        let jacobian = geodetic_jacobian(lat, lon, height).unwrap();
        for (column, step) in steps.into_iter().enumerate() {
            let numeric = centered(lat, lon, height, step);
            let scale = step[column];
            for row in 0..3 {
                let analytic = jacobian.ecef_m_per_unit[row][column] * scale;
                assert!(
                    (analytic - numeric[row]).abs() < 1.0e-6,
                    "{lat} col {column} row {row}: {analytic} != {}",
                    numeric[row]
                );
            }
        }
    }
}

#[test]
fn units_stay_explicit_and_poles_report_rank_loss() {
    let equator = geodetic_jacobian(0.0, 0.0, 0.0).unwrap();
    let lat_m_per_deg = equator.ecef_m_per_unit[2][0];
    let height_m_per_m = equator.ecef_m_per_unit[0][2];
    assert!((lat_m_per_deg - 110_574.0).abs() < 50.0, "{lat_m_per_deg}");
    assert!((height_m_per_m - 1.0).abs() < 1.0e-12, "{height_m_per_m}");
    assert_eq!(equator.rank, 3);

    let north = geodetic_rates_to_ecef(0.0, 0.0, 0.0, [1.0, 0.0, 0.0]).unwrap();
    assert!((north[2] - lat_m_per_deg).abs() < 1.0e-9);

    for lat in [90.0, -90.0] {
        let polar = geodetic_jacobian(lat, 23.0, 10.0).unwrap();
        assert_eq!(polar.rank, 2);
        assert_eq!(
            [
                polar.ecef_m_per_unit[0][1],
                polar.ecef_m_per_unit[1][1],
                polar.ecef_m_per_unit[2][1]
            ],
            [0.0, 0.0, 0.0]
        );
        let moved = geodetic_rates_to_ecef(lat, 23.0, 10.0, [0.0, 1.0, 0.0]).unwrap();
        assert_eq!(moved, [0.0, 0.0, 0.0]);
    }
}

#[test]
fn rejects_invalid_jacobian_and_rate_inputs() {
    assert_eq!(
        geodetic_jacobian(90.000_001, 0.0, 0.0),
        Err(EcefRatesError::InvalidLatitude)
    );
    for value in [f64::NAN, f64::INFINITY, f64::NEG_INFINITY] {
        assert_eq!(
            geodetic_jacobian(value, 0.0, 0.0),
            Err(EcefRatesError::NonFiniteInput)
        );
        assert_eq!(
            geodetic_rates_to_ecef(0.0, 0.0, 0.0, [value, 0.0, 0.0]),
            Err(EcefRatesError::NonFiniteInput)
        );
    }
    let wrapped = geodetic_jacobian(12.0, 190.0, 5.0).unwrap();
    let canonical = geodetic_jacobian(12.0, -170.0, 5.0).unwrap();
    assert_eq!(wrapped, canonical);
}
