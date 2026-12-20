//! Protocol decoding for stored GNSS records.

#![forbid(unsafe_code)]

pub mod baseline;
mod coordinate;
pub mod navigation;
pub mod nmea;
pub mod sentence_clock;
pub mod ubx;
