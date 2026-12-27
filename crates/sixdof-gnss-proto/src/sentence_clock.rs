//! Retain UTC date context while reading stored NMEA sentence logs.

use crate::nmea::{checked_body, NmeaError};

/// Civil UTC date retained from a date-bearing sentence.
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord)]
pub struct CivilDate {
    pub year: u16,
    pub month: u8,
    pub day: u8,
}

/// Time of day with an optional retained UTC date.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct SentenceTime {
    pub date: Option<CivilDate>,
    pub tod_ns: u64,
}

/// Failure to read one stored sentence into the clock.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum SentenceClockError {
    Nmea(NmeaError),
    InvalidTime,
    InvalidDate,
    OutOfOrder,
}

impl std::fmt::Display for SentenceClockError {
    fn fmt(&self, formatter: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        match self {
            Self::Nmea(error) => write!(formatter, "{error}"),
            Self::InvalidTime => formatter.write_str("invalid NMEA time of day"),
            Self::InvalidDate => formatter.write_str("invalid NMEA civil date"),
            Self::OutOfOrder => formatter.write_str("out-of-order sentence time"),
        }
    }
}

impl std::error::Error for SentenceClockError {}

impl From<NmeaError> for SentenceClockError {
    fn from(error: NmeaError) -> Self {
        Self::Nmea(error)
    }
}

/// Stateful reader that retains date context across midnight.
#[derive(Clone, Copy, Debug, Default)]
pub struct SentenceClock {
    date: Option<CivilDate>,
    last_tod_ns: Option<u64>,
    date_unconfirmed: bool,
}

impl SentenceClock {
    /// Starts with no retained date and no previous time of day.
    pub fn new() -> Self {
        Self::default()
    }

    /// Reads one checksummed GGA, RMC or ZDA sentence.
    ///
    /// Time-only records keep the last retained date. A prefix before the
    /// first date-bearing record stays undated. A sentence dated later than
    /// the retained date is ordered by that date, whatever its time of day.
    /// Otherwise a backward jump larger than twelve hours is midnight
    /// rollover. A smaller backward jump is out of order. Once a date is
    /// retained, a time-only record that jumps forward by more than twelve
    /// hours is a late sentence from before midnight and is out of order, so
    /// after a real gap that long within one day, time-only records are
    /// refused until a dated sentence arrives. A refused sentence leaves the
    /// retained date and time unchanged, but a forward jump that cannot be a
    /// sentence reordered within one minute marks the date unconfirmed.
    pub fn observe(&mut self, sentence: &str) -> Result<SentenceTime, SentenceClockError> {
        let record = parse_record(sentence)?;
        let mut date = self.date;
        let newer_date =
            matches!((self.date, record.date), (Some(current), Some(next)) if next > current);
        if let Some(previous) = self.last_tod_ns {
            let time_only = self.date.is_some() && record.date.is_none();
            if time_only && self.date_unconfirmed {
                return Err(SentenceClockError::OutOfOrder);
            }
            if time_only && record.tod_ns > previous && record.tod_ns - previous > HALF_DAY_NS {
                if previous + DAY_NS - record.tod_ns > REORDER_WINDOW_NS {
                    self.date_unconfirmed = true;
                }
                return Err(SentenceClockError::OutOfOrder);
            }
            if !newer_date && record.tod_ns < previous {
                if previous - record.tod_ns > HALF_DAY_NS {
                    date = date.map(next_day).transpose()?;
                } else {
                    return Err(SentenceClockError::OutOfOrder);
                }
            }
        }
        if let Some(record_date) = record.date {
            if date.is_some_and(|current| record_date < current) {
                return Err(SentenceClockError::OutOfOrder);
            }
            date = Some(record_date);
        }
        self.date = date;
        self.last_tod_ns = Some(record.tod_ns);
        self.date_unconfirmed = false;
        Ok(SentenceTime {
            date,
            tod_ns: record.tod_ns,
        })
    }
}

const DAY_NS: u64 = 86_400_000_000_000;
const HALF_DAY_NS: u64 = DAY_NS / 2;
/// Chosen margin for buffering in a stored log, not a value from a standard.
const REORDER_WINDOW_NS: u64 = 60_000_000_000;

fn parse_tod(field: &str) -> Result<u64, SentenceClockError> {
    let (whole, fraction) = match field.split_once('.') {
        Some((whole, fraction)) => (whole, Some(fraction)),
        None => (field, None),
    };
    if whole.len() != 6 || !whole.bytes().all(|byte| byte.is_ascii_digit()) {
        return Err(SentenceClockError::InvalidTime);
    }
    let hour: u8 = whole[0..2]
        .parse()
        .map_err(|_| SentenceClockError::InvalidTime)?;
    let minute: u8 = whole[2..4]
        .parse()
        .map_err(|_| SentenceClockError::InvalidTime)?;
    let second: u8 = whole[4..6]
        .parse()
        .map_err(|_| SentenceClockError::InvalidTime)?;
    if hour > 23 || minute > 59 || second > 59 {
        return Err(SentenceClockError::InvalidTime);
    }
    let nanos = parse_fraction(fraction)?;
    Ok(
        ((u64::from(hour) * 60 + u64::from(minute)) * 60 + u64::from(second)) * 1_000_000_000
            + u64::from(nanos),
    )
}

fn parse_fraction(fraction: Option<&str>) -> Result<u32, SentenceClockError> {
    let Some(fraction) = fraction else {
        return Ok(0);
    };
    if fraction.is_empty() || fraction.len() > 9 || !fraction.bytes().all(|b| b.is_ascii_digit()) {
        return Err(SentenceClockError::InvalidTime);
    }
    let mut nanos = 0u32;
    let mut scale = 100_000_000u32;
    for digit in fraction.bytes() {
        nanos += u32::from(digit - b'0') * scale;
        scale /= 10;
    }
    Ok(nanos)
}

fn parse_rmc_date(field: &str) -> Result<CivilDate, SentenceClockError> {
    if field.len() != 6 || !field.bytes().all(|byte| byte.is_ascii_digit()) {
        return Err(SentenceClockError::InvalidDate);
    }
    let day = field[0..2]
        .parse()
        .map_err(|_| SentenceClockError::InvalidDate)?;
    let month = field[2..4]
        .parse()
        .map_err(|_| SentenceClockError::InvalidDate)?;
    let yy: u16 = field[4..6]
        .parse()
        .map_err(|_| SentenceClockError::InvalidDate)?;
    let year = if yy >= 80 { 1900 + yy } else { 2000 + yy };
    civil_date(year, month, day)
}

fn parse_zda_date(day: &str, month: &str, year: &str) -> Result<CivilDate, SentenceClockError> {
    if day.len() != 2 || month.len() != 2 || year.len() != 4 {
        return Err(SentenceClockError::InvalidDate);
    }
    let digits = |field: &str| field.bytes().all(|byte| byte.is_ascii_digit());
    if !(digits(day) && digits(month) && digits(year)) {
        return Err(SentenceClockError::InvalidDate);
    }
    civil_date(
        year.parse().map_err(|_| SentenceClockError::InvalidDate)?,
        month.parse().map_err(|_| SentenceClockError::InvalidDate)?,
        day.parse().map_err(|_| SentenceClockError::InvalidDate)?,
    )
}

fn civil_date(year: u16, month: u8, day: u8) -> Result<CivilDate, SentenceClockError> {
    let dim = days_in_month(year, month).ok_or(SentenceClockError::InvalidDate)?;
    if day == 0 || day > dim {
        return Err(SentenceClockError::InvalidDate);
    }
    Ok(CivilDate { year, month, day })
}

fn days_in_month(year: u16, month: u8) -> Option<u8> {
    Some(match month {
        1 | 3 | 5 | 7 | 8 | 10 | 12 => 31,
        4 | 6 | 9 | 11 => 30,
        2 if year.is_multiple_of(4) && (!year.is_multiple_of(100) || year.is_multiple_of(400)) => {
            29
        }
        2 => 28,
        _ => return None,
    })
}

fn next_day(date: CivilDate) -> Result<CivilDate, SentenceClockError> {
    let dim = days_in_month(date.year, date.month).ok_or(SentenceClockError::InvalidDate)?;
    if date.day < dim {
        return Ok(CivilDate {
            day: date.day + 1,
            ..date
        });
    }
    if date.month < 12 {
        return Ok(CivilDate {
            month: date.month + 1,
            day: 1,
            ..date
        });
    }
    let year = date
        .year
        .checked_add(1)
        .ok_or(SentenceClockError::InvalidDate)?;
    Ok(CivilDate {
        year,
        month: 1,
        day: 1,
    })
}

struct ParsedRecord {
    tod_ns: u64,
    date: Option<CivilDate>,
}

fn parse_record(sentence: &str) -> Result<ParsedRecord, SentenceClockError> {
    let mut fields = checked_body(sentence)?.split(',');
    let header = fields.next().ok_or(NmeaError::UnsupportedRecord)?;
    let [first, second, record @ ..] = header.as_bytes() else {
        return Err(NmeaError::UnsupportedRecord.into());
    };
    if !first.is_ascii_uppercase() || !second.is_ascii_uppercase() {
        return Err(NmeaError::UnsupportedRecord.into());
    }
    let rest: Vec<&str> = fields.collect();
    match record {
        b"GGA" => parse_gga(&rest),
        b"RMC" => parse_rmc(&rest),
        b"ZDA" => parse_zda(&rest),
        _ => Err(NmeaError::UnsupportedRecord.into()),
    }
}

fn parse_gga(fields: &[&str]) -> Result<ParsedRecord, SentenceClockError> {
    if fields.len() != 14 {
        return Err(NmeaError::InvalidFieldCount.into());
    }
    Ok(ParsedRecord {
        tod_ns: parse_tod(fields[0])?,
        date: None,
    })
}

fn parse_rmc(fields: &[&str]) -> Result<ParsedRecord, SentenceClockError> {
    if !(11..=13).contains(&fields.len()) {
        return Err(NmeaError::InvalidFieldCount.into());
    }
    let date = if fields[8].is_empty() {
        None
    } else {
        Some(parse_rmc_date(fields[8])?)
    };
    Ok(ParsedRecord {
        tod_ns: parse_tod(fields[0])?,
        date,
    })
}

fn parse_zda(fields: &[&str]) -> Result<ParsedRecord, SentenceClockError> {
    if fields.len() != 6 {
        return Err(NmeaError::InvalidFieldCount.into());
    }
    Ok(ParsedRecord {
        tod_ns: parse_tod(fields[0])?,
        date: Some(parse_zda_date(fields[1], fields[2], fields[3])?),
    })
}
