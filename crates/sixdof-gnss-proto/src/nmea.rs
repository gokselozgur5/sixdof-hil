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

pub(crate) fn checked_body(sentence: &str) -> Result<&str, NmeaError> {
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

/// Decode the horizontal position from one checksummed GGA or RMC sentence.
///
/// Accepts two uppercase talker letters and an optional LF or CRLF terminator.
/// GGA quality zero, RMC status `V`, and RMC mode `N` yield `None`.
/// Positions, if supplied, must be complete even for a missing fix.
/// RMC accepts the base fields followed by optional mode and navigation status.
/// Non-position metadata such as time and altitude is ignored. Receiver time
/// does not drive simulation ticks.
pub fn decode_position(sentence: &str) -> Result<Option<Position>, NmeaError> {
    let mut fields = checked_body(sentence)?.split(',');
    let header = fields.next().ok_or(NmeaError::UnsupportedRecord)?;
    let [first, second, record @ ..] = header.as_bytes() else {
        return Err(NmeaError::UnsupportedRecord);
    };
    if !first.is_ascii_uppercase() || !second.is_ascii_uppercase() {
        return Err(NmeaError::UnsupportedRecord);
    }
    match record {
        b"GGA" => decode_gga(fields),
        b"RMC" => decode_rmc(fields),
        _ => Err(NmeaError::UnsupportedRecord),
    }
}

fn decode_gga(fields: std::str::Split<'_, char>) -> Result<Option<Position>, NmeaError> {
    let fields: Vec<_> = fields.take(15).collect();
    let [_, lat, ns, lon, ew, quality, _, _, _, _, _, _, _, _] = fields.as_slice() else {
        return Err(NmeaError::InvalidFieldCount);
    };
    let valid = match quality.as_bytes() {
        b"0" => false,
        [b'1'..=b'8'] => true,
        _ => return Err(NmeaError::InvalidFixIndicator),
    };
    position(&[lat, ns, lon, ew], valid)
}

fn decode_rmc(fields: std::str::Split<'_, char>) -> Result<Option<Position>, NmeaError> {
    let fields: Vec<_> = fields.take(14).collect();
    let [_, status, lat, ns, lon, ew, _, _, _, _, _, tail @ ..] = fields.as_slice() else {
        return Err(NmeaError::InvalidFieldCount);
    };
    if tail.len() > 2 {
        return Err(NmeaError::InvalidFieldCount);
    }

    let active = match *status {
        "A" => true,
        "V" => false,
        _ => return Err(NmeaError::InvalidFixIndicator),
    };
    let valid = active && tail.first() != Some(&"N");
    position(&[lat, ns, lon, ew], valid)
}
