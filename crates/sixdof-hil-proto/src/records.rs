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
