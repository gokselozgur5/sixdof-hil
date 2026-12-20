use sixdof_env::{somigliana_gravity_m_s2, SomiglianaError};

#[test]
fn matches_equatorial_midlatitude_and_polar_gravity() {
    // Independent WGS 84 normal-gravity references in meters per second
    // squared. Equator and pole are the defining theoretical values.
    // Midlatitude uses the closed form with published semi-axes and polar
    // gravity, which is independent of Somigliana's k-constant.
    let fixtures = [
        (0.0, 9.780_325_335_9),
        (45.0, 9.806_197_769_343_78),
        (90.0, 9.832_184_937_8),
    ];

    for (lat_deg, expected_m_s2) in fixtures {
        let actual_m_s2 = somigliana_gravity_m_s2(lat_deg).unwrap();
        assert!(
            (actual_m_s2 - expected_m_s2).abs() < 1e-10,
            "{lat_deg} deg: {actual_m_s2} m/s^2 != {expected_m_s2} m/s^2"
        );
    }
}

#[test]
fn keeps_north_south_symmetry_in_meters_per_second_squared() {
    for lat_deg in [0.0, 15.0, 32.5, 45.0, 67.25, 90.0] {
        let north_m_s2 = somigliana_gravity_m_s2(lat_deg).unwrap();
        let south_m_s2 = somigliana_gravity_m_s2(-lat_deg).unwrap();
        assert_eq!(
            north_m_s2.to_bits(),
            south_m_s2.to_bits(),
            "{lat_deg} deg: {north_m_s2} m/s^2 != {south_m_s2} m/s^2"
        );
        assert!(
            (9.78..9.84).contains(&north_m_s2),
            "{lat_deg} deg: {north_m_s2} is outside local acceleration in m/s^2"
        );
    }
}

#[test]
fn rejects_nonfinite_and_out_of_range_latitude() {
    for lat_deg in [-90.000_001, 90.000_001] {
        assert_eq!(
            somigliana_gravity_m_s2(lat_deg),
            Err(SomiglianaError::InvalidLatitude)
        );
    }
    for lat_deg in [f64::NAN, f64::INFINITY, f64::NEG_INFINITY] {
        assert_eq!(
            somigliana_gravity_m_s2(lat_deg),
            Err(SomiglianaError::NonFiniteInput)
        );
    }
}
