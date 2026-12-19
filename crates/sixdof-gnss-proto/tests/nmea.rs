use sixdof_gnss_proto::nmea::{decode_position, Position};

#[test]
fn decodes_literal_gga_and_rmc_positions() {
    let gga = "$GPGGA,123519,4807.038,N,01131.000,E,1,08,0.9,545.4,M,46.9,M,,*47\r\n";
    let position = decode_position(gga).unwrap().unwrap();
    assert!((position.latitude_deg - 48.1173).abs() < 1e-9);
    assert!((position.longitude_deg - 11.5166666667).abs() < 1e-9);

    let rmc = "$GNRMC,120000,A,1234.500,S,12345.600,W,,,010100,,,A,S*1b\n";
    let position = decode_position(rmc).unwrap().unwrap();
    assert!((position.latitude_deg - (-12.575)).abs() < 1e-9);
    assert!((position.longitude_deg - (-123.76)).abs() < 1e-9);
}

#[test]
fn distinguishes_missing_fixes_from_zero_position() {
    let zero = "$GNGGA,120000,0000.000,N,00000.000,E,1,00,,,M,,M,,*41";
    assert_eq!(
        decode_position(zero),
        Ok(Some(Position {
            latitude_deg: 0.0,
            longitude_deg: 0.0,
        }))
    );

    for missing in [
        "$GNGGA,120000,,,,,0,00,,,M,,M,,*7B",
        "$GNRMC,120000,V,1234.500,S,12345.600,W,,,010100,,,A,V*09",
        "$GNRMC,120000,A,,,,,,,010100,,,N,V*23",
    ] {
        assert_eq!(decode_position(missing), Ok(None), "{missing}");
    }
}
