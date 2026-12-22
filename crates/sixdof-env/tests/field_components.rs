use sixdof_env::geomagnetic_field;

fn reference_magnitudes([north, east, down]: [f64; 3]) -> (f64, f64) {
    let horizontal_squared = north * north + east * east;
    (
        horizontal_squared.sqrt(),
        (horizontal_squared + down * down).sqrt(),
    )
}

fn assert_near(element: &str, actual: f64, expected: f64, tolerance: f64) {
    assert!(
        (actual - expected).abs() < tolerance,
        "{element}: expected {expected} within {tolerance}, got {actual}"
    );
}

#[test]
fn reconstructs_field_elements_from_recorded_vectors() {
    // NOAA WMM2025 Table 6, epoch 2025.0, surface points with positive north field.
    let fixtures = [
        (80.0, 0.0, [6521.6, 145.9, 54791.5]),
        (0.0, 120.0, [39677.8, -109.6, -10580.2]),
    ];
    for (lat, lon, reference_ned) in fixtures {
        let field = geomagnetic_field(lat, lon, 0.0, 2025.0).unwrap();
        let (horizontal, total) = reference_magnitudes(reference_ned);
        let [north, east, down] = reference_ned;
        let declination = (east / north).atan().to_degrees();
        let inclination = (down / total).asin().to_degrees();
        let heading = field.declination_deg.expect("valid declination");
        assert_near("horizontal", field.horizontal_nt, horizontal, 0.2);
        assert_near("total", field.total_nt, total, 0.2);
        assert_near("declination", heading, declination, 0.002);
        assert_near("inclination", field.inclination_deg, inclination, 0.002);
    }
}

#[test]
fn suppresses_declination_inside_magnetic_blackout_zone() {
    let field = geomagnetic_field(89.0, -121.0, 28_000.0, 2025.0).unwrap();
    let (horizontal, total) = reference_magnitudes(field.field_ned_nt);
    let inclination = (field.field_ned_nt[2] / total).asin().to_degrees();
    // NOAA WMM2025 blackout reference rounded to the nearest nanotesla.
    assert_near("fixture horizontal", horizontal, 1504.0, 1.0);
    assert_near("horizontal", field.horizontal_nt, horizontal, 1e-8);
    assert_near("total", field.total_nt, total, 1e-8);
    assert_near("inclination", field.inclination_deg, inclination, 1e-8);
    assert_eq!(field.declination_deg, None);
}
