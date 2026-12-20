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
