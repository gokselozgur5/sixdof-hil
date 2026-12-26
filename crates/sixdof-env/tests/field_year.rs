use sixdof_env::{geomagnetic_field, geomagnetic_field_on_date, FieldError};

#[test]
fn leap_year_dates_match_calendar_reference() {
    // At midnight, July 2 starts after 183 days and December 31 after 365.
    let fixtures = [
        (1, 1, 2028.0),
        (7, 2, 2028.5),
        (12, 31, 2028.0 + 365.0 / 366.0),
    ];
    for (month, day, epoch) in fixtures {
        let expected = geomagnetic_field(80.0, 0.0, 0.0, epoch).unwrap();
        let actual = geomagnetic_field_on_date(80.0, 0.0, 0.0, 2028, month, day).unwrap();
        assert_eq!(actual, expected, "2028-{month:02}-{day:02}");
    }
}

#[test]
fn dates_outside_model_epoch_are_rejected() {
    for (year, month, day) in [(2024, 12, 31), (2030, 1, 2), (2031, 1, 1)] {
        assert_eq!(
            geomagnetic_field_on_date(0.0, 0.0, 0.0, year, month, day),
            Err(FieldError::UnavailableEpoch)
        );
    }
    for (year, epoch) in [(2025, 2025.0), (2030, 2030.0)] {
        assert_eq!(
            geomagnetic_field_on_date(80.0, 0.0, 0.0, year, 1, 1).unwrap(),
            geomagnetic_field(80.0, 0.0, 0.0, epoch).unwrap()
        );
    }
}

#[test]
fn invalid_calendar_dates_are_rejected() {
    for (year, month, day) in [
        (2028, 0, 1),
        (2028, 13, 1),
        (2028, 1, 0),
        (2028, 2, 30),
        (2027, 2, 29),
        (2028, 4, 31),
    ] {
        assert_eq!(
            geomagnetic_field_on_date(0.0, 0.0, 0.0, year, month, day),
            Err(FieldError::UnavailableEpoch)
        );
    }
}
