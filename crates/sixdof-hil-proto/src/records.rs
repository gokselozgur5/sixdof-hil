//! Simulation records with a little-endian CRC-32C trailer.

use crate::crc::crc32c;

const TRAILER_LEN: usize = core::mem::size_of::<u32>();

/// An error while encoding or validating a protected record.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum RecordError {
    /// The protected record length exceeds the range of `usize`.
    LengthOverflow,
    /// The destination cannot hold the payload and trailer.
    BufferTooSmall { required: usize },
    /// The record is shorter than the checksum trailer.
    TruncatedRecord,
    /// The checksum trailer does not match the payload.
    Crc32cMismatch,
}

/// Writes the payload followed by its four-byte little-endian CRC-32C.
///
/// Returns the number of bytes written. The destination is unchanged on error,
/// and bytes past the record are left untouched.
///
/// # Errors
///
/// Returns [`RecordError::LengthOverflow`] if the record length overflows or
/// [`RecordError::BufferTooSmall`] if the destination cannot hold it.
pub fn encode(payload: &[u8], destination: &mut [u8]) -> Result<usize, RecordError> {
    let required = payload
        .len()
        .checked_add(TRAILER_LEN)
        .ok_or(RecordError::LengthOverflow)?;
    let record = destination
        .get_mut(..required)
        .ok_or(RecordError::BufferTooSmall { required })?;
    let (body, trailer) = record.split_at_mut(payload.len());
    body.copy_from_slice(payload);
    trailer.copy_from_slice(&crc32c(payload).to_le_bytes());
    Ok(required)
}

/// Validates a protected record and borrows its payload.
///
/// # Errors
///
/// Returns [`RecordError::TruncatedRecord`] if there are fewer than four bytes
/// and [`RecordError::Crc32cMismatch`] if the trailer differs from the checksum.
pub fn decode(record: &[u8]) -> Result<&[u8], RecordError> {
    let (payload, trailer) = record
        .split_last_chunk::<TRAILER_LEN>()
        .ok_or(RecordError::TruncatedRecord)?;
    if crc32c(payload) != u32::from_le_bytes(*trailer) {
        return Err(RecordError::Crc32cMismatch);
    }
    Ok(payload)
}

impl core::fmt::Display for RecordError {
    fn fmt(&self, formatter: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        match self {
            Self::LengthOverflow => formatter.write_str("protected record length overflow"),
            Self::BufferTooSmall { required } => {
                write!(formatter, "record destination requires {required} bytes")
            }
            Self::TruncatedRecord => {
                formatter.write_str("record is shorter than its CRC-32C trailer")
            }
            Self::Crc32cMismatch => formatter.write_str("record CRC-32C mismatch"),
        }
    }
}

impl std::error::Error for RecordError {}
