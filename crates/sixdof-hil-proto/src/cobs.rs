//! Allocation-free Consistent Overhead Byte Stuffing (COBS) record framing.

const MAX_RUN: usize = 254;

/// An error while sizing, encoding, or decoding a COBS record.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum CobsError {
    /// The encoded length exceeds the range of `usize`.
    LengthOverflow,
    /// The destination cannot hold the complete result.
    BufferTooSmall { required: usize },
}

/// Returns the exact encoded length, including the terminating zero delimiter.
///
/// # Errors
///
/// Returns [`CobsError::LengthOverflow`] if the result cannot fit in `usize`.
pub fn encoded_len(payload: &[u8]) -> Result<usize, CobsError> {
    let extra_blocks: usize = payload
        .rsplit(|&byte| byte == 0)
        .enumerate()
        .map(|(index, run)| run.len().saturating_sub(usize::from(index == 0)) / MAX_RUN)
        .sum();
    payload
        .len()
        .checked_add(extra_blocks)
        .and_then(|length| length.checked_add(2))
        .ok_or(CobsError::LengthOverflow)
}

/// Encodes a payload as one COBS record with a trailing zero delimiter.
///
/// Returns the number of bytes written. The destination is unchanged on error,
/// and bytes beyond the record are left untouched.
///
/// # Errors
///
/// Returns [`CobsError::LengthOverflow`] if the encoded length overflows or
/// [`CobsError::BufferTooSmall`] if the destination is too short.
pub fn encode(payload: &[u8], destination: &mut [u8]) -> Result<usize, CobsError> {
    let required = encoded_len(payload)?;
    let record = destination
        .get_mut(..required)
        .ok_or(CobsError::BufferTooSmall { required })?;
    let mut code_index = 0;
    let mut cursor = 1;
    for &byte in payload {
        if byte != 0 {
            record[cursor] = byte;
            cursor += 1;
        }
        let code = cursor - code_index;
        if byte == 0 || code > MAX_RUN {
            record[code_index] = code as u8;
            code_index = cursor;
            cursor += 1;
        }
    }
    let delimiter = required - 1;
    if code_index < delimiter {
        record[code_index] = (cursor - code_index) as u8;
    }
    record[delimiter] = 0;
    Ok(required)
}
