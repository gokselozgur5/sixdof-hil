//! Allocation-free Consistent Overhead Byte Stuffing (COBS) record framing.

const MAX_RUN: usize = 254;

/// An error while sizing, encoding, or decoding a COBS record.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum CobsError {
    /// The encoded length exceeds the range of `usize`.
    LengthOverflow,
    /// The destination cannot hold the complete result.
    BufferTooSmall { required: usize },
    /// The input is not one complete zero-delimited COBS record.
    MalformedRecord,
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

/// Returns the worst-case encoded length for a payload of `payload_len` bytes.
///
/// The bound includes the terminating zero delimiter and does not inspect
/// payload bytes. A destination of this size can hold any encoding of that
/// length.
///
/// # Errors
///
/// Returns [`CobsError::LengthOverflow`] if the result cannot fit in `usize`.
pub fn max_encoded_len(payload_len: usize) -> Result<usize, CobsError> {
    let extra_blocks = payload_len.saturating_sub(1) / MAX_RUN;
    payload_len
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

/// Validates one zero-delimited COBS record and returns its decoded length.
///
/// # Errors
///
/// Returns [`CobsError::MalformedRecord`] for a missing delimiter, an empty
/// encoded body, an interior zero, or a truncated block.
pub fn decoded_len(record: &[u8]) -> Result<usize, CobsError> {
    visit_blocks(record, |_, _| {})
}

fn visit_blocks(record: &[u8], mut visit: impl FnMut(&[u8], bool)) -> Result<usize, CobsError> {
    let mut body = record
        .strip_suffix(&[0])
        .ok_or(CobsError::MalformedRecord)?;
    if body.is_empty() {
        return Err(CobsError::MalformedRecord);
    }
    let mut length = 0;
    while let Some((&code, rest)) = body.split_first() {
        let count = usize::from(code.checked_sub(1).ok_or(CobsError::MalformedRecord)?);
        let (block, remaining) = rest
            .split_at_checked(count)
            .ok_or(CobsError::MalformedRecord)?;
        if block.contains(&0) {
            return Err(CobsError::MalformedRecord);
        }
        let insert_zero = count < MAX_RUN && !remaining.is_empty();
        visit(block, insert_zero);
        length += count + usize::from(insert_zero);
        body = remaining;
    }
    Ok(length)
}

/// Decodes one complete zero-delimited COBS record into the destination.
///
/// Returns the number of bytes written. The destination is unchanged on error,
/// and bytes beyond the decoded payload are left untouched.
///
/// # Errors
///
/// Returns [`CobsError::MalformedRecord`] if validation fails or
/// [`CobsError::BufferTooSmall`] if the destination is too short.
pub fn decode(record: &[u8], destination: &mut [u8]) -> Result<usize, CobsError> {
    let required = decoded_len(record)?;
    let payload = destination
        .get_mut(..required)
        .ok_or(CobsError::BufferTooSmall { required })?;
    let mut cursor = 0;
    // The first pass validated the entire immutable record before any writes.
    visit_blocks(record, |block, insert_zero| {
        let end = cursor + block.len();
        payload[cursor..end].copy_from_slice(block);
        cursor = end;
        if insert_zero {
            payload[cursor] = 0;
            cursor += 1;
        }
    })
}

impl core::fmt::Display for CobsError {
    fn fmt(&self, formatter: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        match self {
            Self::LengthOverflow => formatter.write_str("COBS record length overflow"),
            Self::BufferTooSmall { required } => {
                write!(formatter, "COBS destination requires {required} bytes")
            }
            Self::MalformedRecord => formatter.write_str("malformed COBS record"),
        }
    }
}

impl std::error::Error for CobsError {}
