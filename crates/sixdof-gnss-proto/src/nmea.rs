//! Decoding for stored NMEA 0183 sentences.

/// Failure to decode one NMEA sentence.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum NmeaError {
    InvalidFraming,
    InvalidChecksum,
    ChecksumMismatch,
    UnsupportedRecord,
    InvalidFieldCount,
    InvalidFixIndicator,
    InvalidCoordinate,
}

impl std::fmt::Display for NmeaError {
    fn fmt(&self, formatter: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        formatter.write_str(match self {
            Self::InvalidFraming => "invalid NMEA sentence framing",
            Self::InvalidChecksum => "expected a two-digit hexadecimal NMEA checksum",
            Self::ChecksumMismatch => "NMEA checksum mismatch",
            Self::UnsupportedRecord => "unsupported NMEA record",
            Self::InvalidFieldCount => "invalid NMEA field count",
            Self::InvalidFixIndicator => "invalid NMEA fix indicator",
            Self::InvalidCoordinate => "invalid NMEA coordinate",
        })
    }
}

impl std::error::Error for NmeaError {}

fn checked_body(sentence: &str) -> Result<&str, NmeaError> {
    let line = sentence
        .strip_suffix("\r\n")
        .or_else(|| sentence.strip_suffix('\n'))
        .unwrap_or(sentence);
    let record = line.strip_prefix('$').ok_or(NmeaError::InvalidFraming)?;
    let (body, checksum) = record.split_once('*').ok_or(NmeaError::InvalidChecksum)?;
    let printable = body.bytes().all(|b| (b' '..=b'~').contains(&b));
    if body.is_empty() || !printable || body.contains('$') {
        return Err(NmeaError::InvalidFraming);
    }
    if checksum.len() != 2 || !checksum.bytes().all(|b| b.is_ascii_hexdigit()) {
        return Err(NmeaError::InvalidChecksum);
    }
    let expected = u8::from_str_radix(checksum, 16).map_err(|_| NmeaError::InvalidChecksum)?;
    if body.bytes().fold(0, |sum, byte| sum ^ byte) != expected {
        return Err(NmeaError::ChecksumMismatch);
    }
    Ok(body)
}

/// A position in signed decimal degrees, positive north and east.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Position {
    pub latitude_deg: f64,
    pub longitude_deg: f64,
}

fn position(fields: &[&str; 4], valid: bool) -> Result<Option<Position>, NmeaError> {
    let [lat, north_south, lon, east_west] = *fields;
    if !valid && fields.iter().all(|field| field.is_empty()) {
        return Ok(None);
    }

    let latitude = crate::coordinate::degrees(lat, 2, 90).ok_or(NmeaError::InvalidCoordinate)?;
    let longitude = crate::coordinate::degrees(lon, 3, 180).ok_or(NmeaError::InvalidCoordinate)?;
    let latitude_deg = match north_south {
        "N" => latitude,
        "S" => -latitude,
        _ => return Err(NmeaError::InvalidCoordinate),
    };
    let longitude_deg = match east_west {
        "E" => longitude,
        "W" => -longitude,
        _ => return Err(NmeaError::InvalidCoordinate),
    };
    Ok(valid.then_some(Position {
        latitude_deg,
        longitude_deg,
    }))
}
