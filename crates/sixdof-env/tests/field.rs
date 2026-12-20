use sixdof_env::{geomagnetic_field, FieldError};

/// Fixed sensor-frame reference in north, east, down order.
const SENSOR_REFERENCE_NED: [f64; 3] = [2.0, 3.0, 5.0];

#[test]
fn matches_documented_components_at_two_dates() {
    assert_eq!(SENSOR_REFERENCE_NED[2], 5.0);
    // NOAA WMM2025 Table 6 at the ellipsoid surface.
    let fixtures = [
        (2025.0, 80.0, 0.0, [6521.6, 145.9, 54791.5]),
        (2025.0, 0.0, 120.0, [39677.8, -109.6, -10580.2]),
        (2025.0, -80.0, 240.0, [6117.5, 15751.9, -52022.5]),
        (2027.5, 80.0, 0.0, [6500.8, 294.5, 54869.4]),
        (2027.5, 0.0, 120.0, [39701.6, -167.4, -10381.8]),
        (2027.5, -80.0, 240.0, [6200.7, 15730.3, -51783.7]),
    ];
    for (epoch, lat, lon, expected) in fixtures {
        let field = geomagnetic_field(lat, lon, 0.0, epoch).unwrap();
        for (actual, want) in field.field_ned_nt.into_iter().zip(expected) {
            assert!((actual - want).abs() < 0.1, "{epoch} {lat} {lon}: {actual}");
        }
        assert_eq!(field.field_ned_nt.len(), SENSOR_REFERENCE_NED.len());
    }
}

#[test]
fn matches_documented_declination_and_inclination_at_two_dates() {
    let fixtures = [
        (2025.0, 80.0, 0.0, 1.28, 83.21),
        (2025.0, 0.0, 120.0, -0.16, -14.93),
        (2025.0, -80.0, 240.0, 68.78, -72.00),
        (2027.5, 80.0, 0.0, 2.59, 83.24),
        (2027.5, 0.0, 120.0, -0.24, -14.65),
        (2027.5, -80.0, 240.0, 68.49, -71.92),
    ];
    for (epoch, lat, lon, declination, inclination) in fixtures {
        let field = geomagnetic_field(lat, lon, 0.0, epoch).unwrap();
        let actual = field.declination_deg.expect("heading");
        assert!((actual - declination).abs() < 0.02);
        assert!((field.inclination_deg - inclination).abs() < 0.02);
    }
}

#[test]
fn rejects_unavailable_epochs_and_undefined_heading() {
    assert_eq!(
        geomagnetic_field(0.0, 0.0, 0.0, 2024.9),
        Err(FieldError::UnavailableEpoch)
    );
    assert_eq!(
        geomagnetic_field(0.0, 0.0, 0.0, 2030.1),
        Err(FieldError::UnavailableEpoch)
    );
    // NOAA WMM2025 test point inside the blackout zone: H = 1504 nT.
    let polar = geomagnetic_field(89.0, -121.0, 28_000.0, 2025.0).unwrap();
    assert!(polar.horizontal_nt < 2000.0);
    assert_eq!(polar.declination_deg, None);
}
