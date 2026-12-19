use sixdof_env::{geodetic_to_ecef, EcefError};

#[test]
fn matches_wgs84_reference_positions() {
    // The equator and pole use the semi-major and semi-minor axes directly.
    // The asymmetric fixture uses the ellipse parameter beta = atan2(b sin(lat),
    // a cos(lat)), then adds height along the outward unit normal.
    let fixtures = [
        ([0.0, 90.0, 0.0], [0.0, 6_378_137.0, 0.0]),
        ([90.0, 23.0, 0.0], [0.0, 0.0, 6_356_752.314_245_179]),
        (
            [-32.5, 145.25, 1_234.5],
            [
                -4_424_990.184_564_25,
                3_069_724.918_636_017,
                -3_407_986.465_188_53,
            ],
        ),
    ];

    for ([lat, lon, height], expected) in fixtures {
        let actual = geodetic_to_ecef(lat, lon, height).unwrap();
        for (actual_m, expected_m) in actual.into_iter().zip(expected) {
            assert!(
                (actual_m - expected_m).abs() < 1e-6,
                "{actual_m} != {expected_m}"
            );
        }
    }
}

#[test]
fn wraps_longitude_and_accepts_negative_height() {
    let west = geodetic_to_ecef(0.0, -90.0, -137.0).unwrap();
    assert!((west[1] + 6_378_000.0).abs() < 1e-6);
    for lon in [270.0, -450.0] {
        assert_eq!(geodetic_to_ecef(0.0, lon, -137.0).unwrap(), west);
    }
    let antimeridian = geodetic_to_ecef(0.0, -180.0, 0.0).unwrap();
    assert_eq!(geodetic_to_ecef(0.0, 180.0, 0.0).unwrap(), antimeridian);
}

#[test]
fn rejects_invalid_geodetic_inputs() {
    for lat in [-90.000_001, 90.000_001] {
        assert_eq!(
            geodetic_to_ecef(lat, 0.0, 0.0),
            Err(EcefError::InvalidLatitude)
        );
    }

    for value in [f64::NAN, f64::INFINITY, f64::NEG_INFINITY] {
        for [lat, lon, height] in [[value, 0.0, 0.0], [0.0, value, 0.0], [0.0, 0.0, value]] {
            assert_eq!(
                geodetic_to_ecef(lat, lon, height),
                Err(EcefError::NonFiniteInput)
            );
        }
    }
}

#[test]
fn extreme_finite_height_at_south_pole_stays_on_axis() {
    assert_eq!(
        geodetic_to_ecef(-90.0, f64::MAX, f64::MAX),
        Ok([0.0, 0.0, -f64::MAX])
    );
}
