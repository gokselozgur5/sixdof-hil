//! Allocation-free Consistent Overhead Byte Stuffing (COBS) record framing.

const MAX_RUN: usize = 254;

/// An error while sizing, encoding, or decoding a COBS record.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum CobsError {
    /// The encoded length exceeds the range of `usize`.
    LengthOverflow,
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
