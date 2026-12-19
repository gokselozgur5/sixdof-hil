//! Framing for local simulation records.

#![forbid(unsafe_code)]

pub mod ack;
pub mod cobs;
pub mod crc;
pub mod header;
pub mod lockstep;
pub mod records;
pub mod stream;
pub mod wire;
