use sixdof_env::somigliana_gravity_m_s2;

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
