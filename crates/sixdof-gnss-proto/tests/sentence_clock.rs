use sixdof_gnss_proto::sentence_clock::{CivilDate, SentenceClock, SentenceClockError};

fn date(year: u16, month: u8, day: u8) -> CivilDate {
    CivilDate { year, month, day }
}

fn tod_ns(hour: u64, minute: u64, second: u64, nanos: u64) -> u64 {
    ((hour * 60 + minute) * 60 + second) * 1_000_000_000 + nanos
}

#[test]
fn reads_timestamps_spanning_midnight_with_fractional_seconds() {
    let mut clock = SentenceClock::new();
    let rmc = clock
        .observe("$GPRMC,235959.250,A,4807.038,N,01131.000,E,022.4,084.4,311223,003.1,W,A*1D")
        .unwrap();
    assert_eq!(rmc.date, Some(date(2023, 12, 31)));
    assert_eq!(rmc.tod_ns, tod_ns(23, 59, 59, 250_000_000));

    let late = clock
        .observe("$GPGGA,235959.750,4807.038,N,01131.000,E,1,08,0.9,545.4,M,46.9,M,,*57")
        .unwrap();
    assert_eq!(late.date, Some(date(2023, 12, 31)));
    assert_eq!(late.tod_ns, tod_ns(23, 59, 59, 750_000_000));

    let wrapped = clock
        .observe("$GPGGA,000000.500,4807.038,N,01131.000,E,1,08,0.9,545.4,M,46.9,M,,*51")
        .unwrap();
    assert_eq!(wrapped.date, Some(date(2024, 1, 1)));
    assert_eq!(wrapped.tod_ns, tod_ns(0, 0, 0, 500_000_000));

    let held = clock
        .observe("$GPGGA,000001.125,4807.038,N,01131.000,E,1,08,0.9,545.4,M,46.9,M,,*53")
        .unwrap();
    assert_eq!(held.date, Some(date(2024, 1, 1)));
    assert_eq!(held.tod_ns, tod_ns(0, 0, 1, 125_000_000));

    let confirmed = clock
        .observe("$GPRMC,000001.500,A,4807.038,N,01131.000,E,022.4,084.4,010124,003.1,W,A*19")
        .unwrap();
    assert_eq!(confirmed.date, Some(date(2024, 1, 1)));

    let zda = clock
        .observe("$GPZDA,000001.750,01,01,2024,00,00*51")
        .unwrap();
    assert_eq!(zda.date, Some(date(2024, 1, 1)));
    assert_eq!(zda.tod_ns, tod_ns(0, 0, 1, 750_000_000));
}

#[test]
fn leaves_unanchored_prefix_undated_and_separates_out_of_order_from_rollover() {
    let mut clock = SentenceClock::new();
    let prefix = clock
        .observe("$GPGGA,123519,4807.038,N,01131.000,E,1,08,0.9,545.4,M,46.9,M,,*47")
        .unwrap();
    assert_eq!(prefix.date, None);
    assert_eq!(prefix.tod_ns, tod_ns(12, 35, 19, 0));

    let later = clock
        .observe("$GPGGA,123520.250,4807.038,N,01131.000,E,1,08,0.9,545.4,M,46.9,M,,*54")
        .unwrap();
    assert_eq!(later.date, None);

    let anchored = clock
        .observe("$GPRMC,123520.500,A,4807.038,N,01131.000,E,022.4,084.4,010124,003.1,W,A*1F")
        .unwrap();
    assert_eq!(anchored.date, Some(date(2024, 1, 1)));

    let mut wrap = SentenceClock::new();
    wrap.observe("$GPGGA,235959.500,,,,,0,00,,,M,,M,,*7C")
        .unwrap();
    let undated_wrap = wrap
        .observe("$GPGGA,000000.500,,,,,0,00,,,M,,M,,*7D")
        .unwrap();
    assert_eq!(undated_wrap.date, None);

    wrap.observe("$GPRMC,000001.000,A,4807.038,N,01131.000,E,022.4,084.4,010124,003.1,W,A*1C")
        .unwrap();
    wrap.observe("$GPGGA,000001.250,4807.038,N,01131.000,E,1,08,0.9,545.4,M,46.9,M,,*52")
        .unwrap();
    assert_eq!(
        wrap.observe("$GPGGA,000001.100,4807.038,N,01131.000,E,1,08,0.9,545.4,M,46.9,M,,*54"),
        Err(SentenceClockError::OutOfOrder)
    );
    let after = wrap
        .observe("$GPGGA,000002.000,4807.038,N,01131.000,E,1,08,0.9,545.4,M,46.9,M,,*56")
        .unwrap();
    assert_eq!(after.date, Some(date(2024, 1, 1)));
    assert_eq!(after.tod_ns, tod_ns(0, 0, 2, 0));
}

#[test]
fn zda_date_fields_with_a_sign_are_refused() {
    let valid = "$GPZDA,000001.00,05,01,2026,00,00*65";
    for signed in [
        "$GPZDA,000001.00,+5,01,2026,00,00*7E",
        "$GPZDA,000001.00,05,+1,2026,00,00*7E",
        "$GPZDA,000001.00,05,01,+026,00,00*7C",
    ] {
        let mut clock = SentenceClock::new();
        assert_eq!(
            clock.observe(signed),
            Err(SentenceClockError::InvalidDate),
            "{signed}"
        );
        let accepted = clock.observe(valid).unwrap();
        assert_eq!(accepted.date, Some(date(2026, 1, 5)));
    }
}

#[test]
fn a_later_date_outweighs_an_earlier_time_of_day() {
    let first = "$GPRMC,100000.000,A,4807.038,N,01131.000,E,022.4,084.4,010126,003.1,W,A*1E";
    let mut clock = SentenceClock::new();
    clock.observe(first).unwrap();
    assert_eq!(
        clock.observe("$GPRMC,085959.000,A,4807.038,N,01131.000,E,022.4,084.4,010126,003.1,W,A*17"),
        Err(SentenceClockError::OutOfOrder)
    );
    let next_day = clock
        .observe("$GPRMC,090000.000,A,4807.038,N,01131.000,E,022.4,084.4,020126,003.1,W,A*15")
        .unwrap();
    assert_eq!(next_day.date, Some(date(2026, 1, 2)));
    assert_eq!(next_day.tod_ns, tod_ns(9, 0, 0, 0));
    let held = clock
        .observe("$GPGGA,090001.000,4807.038,N,01131.000,E,1,08,0.9,545.4,M,46.9,M,,*5C")
        .unwrap();
    assert_eq!(held.date, Some(date(2026, 1, 2)));

    let mut zda_clock = SentenceClock::new();
    zda_clock.observe(first).unwrap();
    let zda = zda_clock
        .observe("$GPZDA,090000.000,02,01,2026,00,00*5A")
        .unwrap();
    assert_eq!(zda.date, Some(date(2026, 1, 2)));
    assert_eq!(zda.tod_ns, tod_ns(9, 0, 0, 0));
}

#[test]
fn a_late_pre_midnight_sentence_after_a_rollover_is_out_of_order() {
    let mut clock = SentenceClock::new();
    clock
        .observe("$GPRMC,235959.000,A,4807.038,N,01131.000,E,022.4,084.4,311223,003.1,W,A*1A")
        .unwrap();
    clock
        .observe("$GPGGA,000000.500,4807.038,N,01131.000,E,1,08,0.9,545.4,M,46.9,M,,*51")
        .unwrap();
    assert_eq!(
        clock.observe("$GPGGA,235959.750,4807.038,N,01131.000,E,1,08,0.9,545.4,M,46.9,M,,*57"),
        Err(SentenceClockError::OutOfOrder)
    );
    let after = clock
        .observe("$GPGGA,000001.125,4807.038,N,01131.000,E,1,08,0.9,545.4,M,46.9,M,,*53")
        .unwrap();
    assert_eq!(after.date, Some(date(2024, 1, 1)));
}

#[test]
fn a_gga_exactly_sixty_seconds_late_keeps_the_date_confirmed() {
    let mut clock = SentenceClock::new();
    clock
        .observe("$GPRMC,000030.000,A,4807.038,N,01131.000,E,022.4,084.4,020124,003.1,W,A*1D")
        .unwrap();
    assert_eq!(
        clock.observe("$GPGGA,235930.000,4807.038,N,01131.000,E,1,08,0.9,545.4,M,46.9,M,,*5A"),
        Err(SentenceClockError::OutOfOrder)
    );
    let next = clock
        .observe("$GPGGA,000031.000,4807.038,N,01131.000,E,1,08,0.9,545.4,M,46.9,M,,*56")
        .unwrap();
    assert_eq!(next.date, Some(date(2024, 1, 2)));
    assert_eq!(next.tod_ns, tod_ns(0, 0, 31, 0));
}

#[test]
fn a_gga_one_nanosecond_beyond_sixty_seconds_leaves_the_date_unconfirmed() {
    let mut clock = SentenceClock::new();
    clock
        .observe("$GPRMC,000030.000,A,4807.038,N,01131.000,E,022.4,084.4,020124,003.1,W,A*1D")
        .unwrap();
    for sentence in [
        "$GPGGA,235929.999999999,4807.038,N,01131.000,E,1,08,0.9,545.4,M,46.9,M,,*5B",
        "$GPGGA,000031.000,4807.038,N,01131.000,E,1,08,0.9,545.4,M,46.9,M,,*56",
    ] {
        assert_eq!(
            clock.observe(sentence),
            Err(SentenceClockError::OutOfOrder),
            "{sentence}"
        );
    }
}

#[test]
fn time_only_sentences_stay_refused_after_a_real_gap_until_a_dated_one() {
    let mut clock = SentenceClock::new();
    clock
        .observe("$GPRMC,100000.000,A,4807.038,N,01131.000,E,022.4,084.4,010124,003.1,W,A*1C")
        .unwrap();
    for refused in [
        "$GPGGA,230000.000,4807.038,N,01131.000,E,1,08,0.9,545.4,M,46.9,M,,*55",
        "$GPGGA,100001.000,4807.038,N,01131.000,E,1,08,0.9,545.4,M,46.9,M,,*54",
    ] {
        assert_eq!(
            clock.observe(refused),
            Err(SentenceClockError::OutOfOrder),
            "{refused}"
        );
    }
    let dated = clock
        .observe("$GPRMC,100002.000,A,4807.038,N,01131.000,E,022.4,084.4,020124,003.1,W,A*1D")
        .unwrap();
    assert_eq!(dated.date, Some(date(2024, 1, 2)));
}

const RMC_0100: &str = "$GPRMC,010000.000,A,4807.038,N,01131.000,E,022.4,084.4,010124,003.1,W,A*1C";
const GGA_2000: &str = "$GPGGA,200000.000,4807.038,N,01131.000,E,1,08,0.9,545.4,M,46.9,M,,*56";

#[test]
fn a_dated_sentence_ends_the_refusal() {
    let mut clock = SentenceClock::new();
    clock.observe(RMC_0100).unwrap();
    assert_eq!(clock.observe(GGA_2000), Err(SentenceClockError::OutOfOrder));
    let rmc = "$GPRMC,200000.000,A,4807.038,N,01131.000,E,022.4,084.4,010124,003.1,W,A*1F";
    for accepted in [rmc, GGA_2000] {
        let time = clock.observe(accepted).unwrap();
        assert_eq!(time.date, Some(date(2024, 1, 1)));
    }
}

#[test]
fn an_undated_prefix_is_not_refused() {
    let mut clock = SentenceClock::new();
    clock
        .observe("$GPGGA,000000.500,4807.038,N,01131.000,E,1,08,0.9,545.4,M,46.9,M,,*51")
        .unwrap();
    let late = clock
        .observe("$GPGGA,235959.750,4807.038,N,01131.000,E,1,08,0.9,545.4,M,46.9,M,,*57")
        .unwrap();
    assert_eq!(late.date, None);
}

#[test]
fn a_time_only_jump_just_over_twelve_hours_is_refused() {
    let mut clock = SentenceClock::new();
    clock.observe(RMC_0100).unwrap();
    assert_eq!(
        clock
            .observe("$GPGGA,130000.000000001,4807.038,N,01131.000,E,1,08,0.9,545.4,M,46.9,M,,*57"),
        Err(SentenceClockError::OutOfOrder)
    );
}

#[test]
fn a_time_only_jump_of_exactly_twelve_hours_is_accepted() {
    let mut clock = SentenceClock::new();
    clock.observe(RMC_0100).unwrap();
    let time = clock
        .observe("$GPGGA,130000.000,4807.038,N,01131.000,E,1,08,0.9,545.4,M,46.9,M,,*56")
        .unwrap();
    assert_eq!(time.date, Some(date(2024, 1, 1)));
}
