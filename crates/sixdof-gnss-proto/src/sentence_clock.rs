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
