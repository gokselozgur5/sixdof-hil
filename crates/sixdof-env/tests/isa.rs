use sixdof_env::isa_atmosphere;

#[test]
fn matches_published_boundary_values() {
    // NASA/TM-2005-213659, Table A1. Pressure tolerance includes table rounding.
    let fixtures = [
        (0.0, 288.15, 101_325.0),
        (11_000.0, 216.65, 22_632.06),
        (20_000.0, 216.65, 5474.89),
        (32_000.0, 228.65, 868.02),
        (47_000.0, 270.65, 110.91),
        (51_000.0, 270.65, 66.94),
        (71_000.0, 214.65, 3.96),
    ];
    for (altitude_m, temperature_k, pressure_pa) in fixtures {
        let actual = isa_atmosphere(altitude_m).unwrap().unwrap();
        assert!((actual.temperature_k - temperature_k).abs() < 1e-9);
        assert!(
            (actual.pressure_pa - pressure_pa).abs() < 0.0051,
            "at {altitude_m} m: {} Pa, expected {pressure_pa} Pa",
            actual.pressure_pa
        );
    }
}

#[test]
fn remains_continuous_at_internal_boundaries() {
    for altitude_m in [11_000.0, 20_000.0, 32_000.0, 47_000.0, 51_000.0, 71_000.0] {
        let boundary = isa_atmosphere(altitude_m).unwrap().unwrap();
        for offset_m in [-0.001, 0.001] {
            let near = isa_atmosphere(altitude_m + offset_m).unwrap().unwrap();
            assert!((near.temperature_k - boundary.temperature_k).abs() < 1e-5);
            assert!((near.pressure_pa / boundary.pressure_pa - 1.0).abs() < 2e-7);
        }
    }
}

#[test]
fn handles_altitudes_at_and_outside_domain_limits() {
    use sixdof_dynamics::SimError;

    for altitude_m in [f64::NAN, f64::INFINITY, f64::NEG_INFINITY] {
        assert_eq!(isa_atmosphere(altitude_m), Err(SimError::NonFiniteState));
    }
    for altitude_m in [-0.001, 84_852.001] {
        assert_eq!(isa_atmosphere(altitude_m), Ok(None));
    }

    // EngiRef 1976 US Standard Atmosphere, top layer endpoint rounded to 0.00001 Pa.
    let top = isa_atmosphere(84_852.0).unwrap().unwrap();
    assert!((top.temperature_k - 186.946).abs() < 1e-9);
    assert!((top.pressure_pa - 0.37338).abs() < 5e-6);

    let below_top = isa_atmosphere(84_851.999).unwrap().unwrap();
    assert!((below_top.temperature_k - top.temperature_k).abs() < 1e-5);
    assert!((below_top.pressure_pa / top.pressure_pa - 1.0).abs() < 2e-7);
}
