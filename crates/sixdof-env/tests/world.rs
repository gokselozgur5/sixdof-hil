use sixdof_dynamics::ned_to_body;
use sixdof_env::{geomagnetic_field, somigliana_gravity_m_s2, FieldError};

const HALF: f64 = std::f64::consts::FRAC_1_SQRT_2;

fn assert_axes(context: &str, quat_nb: [f64; 4], ned: [f64; 3], body: [f64; 3], tol: f64) {
    let actual = ned_to_body(quat_nb, ned).unwrap();
    for (axis, (got, want)) in actual.into_iter().zip(body).enumerate() {
        assert!(
            (got - want).abs() < tol,
            "{context} body axis {axis}: expected {want}, got {got}"
        );
    }
}

#[test]
fn reference_sites_share_ned_axes_under_independent_rotations() {
    // NOAA WMM2025 Table 6: latitude 80, longitude 0, height 0 m, epoch 2025.0.
    // Body forward is east (yaw +90 degrees), so body axes are [E, -N, D].
    // Gravity uses the WGS 84 series expansion of normal gravity.
    let yawed = [HALF, 0.0, 0.0, HALF];
    let field = geomagnetic_field(80.0, 0.0, 0.0, 2025.0).unwrap();
    let body = [145.9, -6521.6, 54791.5];
    assert_axes("80N field", yawed, field.field_ned_nt, body, 0.2);
    let gravity = somigliana_gravity_m_s2(80.0).unwrap();
    assert_axes(
        "80N gravity",
        yawed,
        [0.0, 0.0, gravity],
        [0.0, 0.0, 9.830_615],
        5e-5,
    );

    // Same table: latitude 0, longitude 120. Body nose is up (pitch +90
    // degrees), so body axes are [-D, E, N].
    let pitched = [HALF, 0.0, HALF, 0.0];
    let field = geomagnetic_field(0.0, 120.0, 0.0, 2025.0).unwrap();
    let body = [10580.2, -109.6, 39677.8];
    assert_axes("equator field", pitched, field.field_ned_nt, body, 0.2);
    let gravity = somigliana_gravity_m_s2(0.0).unwrap();
    let body = [-9.780_325_3, 0.0, 0.0];
    assert_axes("equator gravity", pitched, [0.0, 0.0, gravity], body, 5e-5);
}

#[test]
fn field_height_is_in_meters_and_points_down_in_the_north() {
    let surface = geomagnetic_field(45.0, 0.0, 0.0, 2025.0).unwrap();
    let raised = geomagnetic_field(45.0, 0.0, 100_000.0, 2025.0).unwrap();
    assert!(surface.field_ned_nt[2] > 0.0, "surface: {surface:?}");
    assert!(raised.field_ned_nt[2] > 0.0, "100 km: {raised:?}");
    // A dipole falls off with the cube of the geocentric radius (6371 km mean).
    let expected = (6371.0_f64 / 6471.0).powi(3);
    let ratio = raised.total_nt / surface.total_nt;
    assert!(
        (ratio - expected).abs() < 0.01,
        "45N 100 km total ratio: expected {expected}, got {ratio}"
    );
}

#[test]
fn unavailable_magnetic_epoch_leaves_gravity_unchanged() {
    // WGS 84 normal gravity at latitude 45 degrees.
    let check = |when: &str| {
        let gravity = somigliana_gravity_m_s2(45.0).unwrap();
        assert!((gravity - 9.806_198).abs() < 1e-6, "{when}: {gravity}");
        gravity.to_bits()
    };
    let before = check("before the failed field call");
    assert_eq!(
        geomagnetic_field(45.0, 0.0, 0.0, 2031.0),
        Err(FieldError::UnavailableEpoch)
    );
    assert_eq!(check("after the failed field call"), before);
}
