use sixdof_sensors::{pressure_altitude, simulated_pressure, BarometerError};

const STANDARD_PA: f64 = 101_325.0;
const TOP_M: f64 = 84_852.0;

#[test]
fn converts_published_isa_pressures() {
    // NASA/TM-2005-213659, Table A1. Geopotential meters and pascals.
    let fixtures = [
        (0.0, 101_325.0),
        (11_000.0, 22_632.06),
        (20_000.0, 5474.89),
        (32_000.0, 868.02),
        (47_000.0, 110.91),
        (51_000.0, 66.94),
        (71_000.0, 3.96),
    ];
    for (expected_m, pressure_pa) in fixtures {
        let pressure_tolerance_pa = 0.0051;
        assert!(
            (simulated_pressure(expected_m).unwrap() - pressure_pa).abs() < pressure_tolerance_pa
        );
        // Allow for pressure table rounding using an upper bound on ISA scale height.
        let tolerance_m = 9000.0 * pressure_tolerance_pa / pressure_pa;
        let actual_m = pressure_altitude(pressure_pa, STANDARD_PA).unwrap();
        assert!((actual_m - expected_m).abs() < tolerance_m, "{actual_m} m");
    }
}

#[test]
fn round_trips_inside_layers_and_across_transitions() {
    for altitude_m in [
        1000.0, 15_000.0, 25_000.0, 40_000.0, 49_000.0, 60_000.0, 80_000.0,
    ] {
        let pressure_pa = simulated_pressure(altitude_m).unwrap();
        let actual_m = pressure_altitude(pressure_pa, STANDARD_PA).unwrap();
        assert!((actual_m - altitude_m).abs() < 1e-6, "{actual_m} m");
    }
    for boundary_m in [11_000.0, 20_000.0, 32_000.0, 47_000.0, 51_000.0, 71_000.0] {
        for altitude_m in [boundary_m - 0.001, boundary_m, boundary_m + 0.001] {
            let pressure_pa = simulated_pressure(altitude_m).unwrap();
            let actual_m = pressure_altitude(pressure_pa, STANDARD_PA).unwrap();
            assert!((actual_m - altitude_m).abs() < 1e-6, "{actual_m} m");
        }
    }
}

#[test]
fn reference_pressure_changes_indicated_altitude() {
    let pressure_pa = 22_632.06;
    let standard_m = pressure_altitude(pressure_pa, STANDARD_PA).unwrap();
    let higher_reference_m = pressure_altitude(pressure_pa, 105_000.0).unwrap();
    assert!(higher_reference_m > standard_m);

    let half_reference_m = pressure_altitude(pressure_pa / 2.0, STANDARD_PA / 2.0).unwrap();
    assert!((half_reference_m - standard_m).abs() < 1e-6);
}

#[test]
fn includes_both_endpoints_and_rejects_pressures_outside_them() {
    let top_pa = simulated_pressure(TOP_M).unwrap();
    assert!((top_pa - 0.37338).abs() < 5e-6);
    for (reference_pa, minimum_pa) in [
        (STANDARD_PA, top_pa),
        (105_000.0, (top_pa / STANDARD_PA) * 105_000.0),
    ] {
        assert_eq!(pressure_altitude(reference_pa, reference_pa), Ok(0.0));
        assert_eq!(pressure_altitude(minimum_pa, reference_pa), Ok(TOP_M));
        for outside_pa in [reference_pa + 0.01, minimum_pa - 0.00001] {
            assert_eq!(
                pressure_altitude(outside_pa, reference_pa),
                Err(BarometerError::PressureOutOfRange)
            );
        }
    }
}

#[test]
fn rejects_invalid_atmosphere_inputs() {
    for invalid in [0.0, -1.0, f64::NAN, f64::INFINITY, f64::NEG_INFINITY] {
        assert_eq!(
            pressure_altitude(invalid, STANDARD_PA),
            Err(BarometerError::InvalidPressure)
        );
        assert_eq!(
            pressure_altitude(STANDARD_PA, invalid),
            Err(BarometerError::InvalidReferencePressure)
        );
    }
    for invalid_m in [
        -0.001,
        TOP_M + 0.001,
        f64::NAN,
        f64::INFINITY,
        f64::NEG_INFINITY,
    ] {
        assert_eq!(
            simulated_pressure(invalid_m),
            Err(BarometerError::InvalidAltitude)
        );
    }
}
