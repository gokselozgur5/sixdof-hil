//! Retain UTC date context while reading stored NMEA sentence logs.

use crate::nmea::NmeaError;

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
}

impl SentenceClock {
    /// Starts with no retained date and no previous time of day.
    pub fn new() -> Self {
        Self::default()
    }
}
