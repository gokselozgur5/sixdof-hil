//! Incremental decoding of zero-delimited simulation records.

use crate::{cobs, records};

/// A rejected stream frame.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum StreamError {
    EncodedFrameTooLong,
    Cobs(cobs::CobsError),
    Record(records::RecordError),
}

/// A stream decoder backed by caller-owned scratch buffers.
pub struct StreamDecoder<'a> {
    encoded: &'a mut [u8],
    decoded: &'a mut [u8],
    pending: Option<usize>,
}

impl<'a> StreamDecoder<'a> {
    pub fn new(encoded: &'a mut [u8], decoded: &'a mut [u8]) -> Self {
        Self {
            encoded,
            decoded,
            pending: Some(0),
        }
    }

    /// Consumes one byte and returns an outcome only at a frame delimiter.
    pub fn push_byte(&mut self, byte: u8) -> Option<Result<&[u8], StreamError>> {
        if byte != 0 {
            self.pending = self.pending.and_then(|index| {
                *self.encoded.get_mut(index)? = byte;
                Some(index + 1)
            });
            return None;
        }

        let end = match self.pending.replace(0) {
            Some(end) if end < self.encoded.len() => end,
            _ => return Some(Err(StreamError::EncodedFrameTooLong)),
        };
        self.encoded[end] = 0;
        let result = cobs::decode(&self.encoded[..=end], self.decoded)
            .map_err(StreamError::Cobs)
            .and_then(|len| records::decode(&self.decoded[..len]).map_err(StreamError::Record));
        Some(result)
    }
}
