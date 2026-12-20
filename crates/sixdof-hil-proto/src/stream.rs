//! Incremental decoding of zero-delimited simulation records.

use crate::{cobs, records};

/// A rejected stream frame.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum StreamError {
    /// The frame, including its delimiter, exceeds the encoded buffer.
    EncodedFrameTooLong,
    /// The COBS frame is malformed or the decoded buffer is too small.
    Cobs(cobs::CobsError),
    /// The protected record is truncated or its checksum is invalid.
    Record(records::RecordError),
}

/// Result of ending a local recording.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum StreamFinish {
    /// The stream ended on a delimiter or before any leftover byte.
    Complete,
    /// The stream ended inside a frame.
    Incomplete {
        /// Byte offset of the incomplete suffix from the start of the stream.
        offset: usize,
        /// Partial COBS code, truncated checksum, or another stream error.
        error: StreamError,
    },
}

/// A stream decoder backed by caller-owned scratch buffers.
pub struct StreamDecoder<'a> {
    encoded: &'a mut [u8],
    decoded: &'a mut [u8],
    pending: Option<usize>,
    consumed: usize,
    suffix_start: usize,
}

impl<'a> StreamDecoder<'a> {
    /// Uses separate scratch buffers for the COBS frame and protected record.
    ///
    /// The encoded buffer must accommodate the delimiter and the decoded
    /// buffer must accommodate the CRC-32C trailer.
    pub fn new(encoded: &'a mut [u8], decoded: &'a mut [u8]) -> Self {
        Self {
            encoded,
            decoded,
            pending: Some(0),
            consumed: 0,
            suffix_start: 0,
        }
    }

    /// Consumes a chunk and reports each delimited frame in input order.
    ///
    /// An unfinished frame carries over to the next call. Errors are reported
    /// once at the delimiter, and decoding continues with the next byte.
    /// Copy payloads in the callback if they must outlive the call.
    pub fn push(&mut self, input: &[u8], mut on_frame: impl FnMut(Result<&[u8], StreamError>)) {
        for &byte in input {
            if let Some(frame) = self.push_byte(byte) {
                on_frame(frame);
            }
        }
    }

    /// Consumes one byte and returns an outcome only at a frame delimiter.
    pub fn push_byte(&mut self, byte: u8) -> Option<Result<&[u8], StreamError>> {
        self.consumed = self.consumed.saturating_add(1);
        if byte != 0 {
            self.pending = self.pending.and_then(|index| {
                *self.encoded.get_mut(index)? = byte;
                Some(index + 1)
            });
            return None;
        }

        let end = match self.pending.replace(0) {
            Some(end) if end < self.encoded.len() => end,
            _ => {
                self.suffix_start = self.consumed;
                return Some(Err(StreamError::EncodedFrameTooLong));
            }
        };
        self.encoded[end] = 0;
        let result = cobs::decode(&self.encoded[..=end], self.decoded)
            .map_err(StreamError::Cobs)
            .and_then(|len| records::decode(&self.decoded[..len]).map_err(StreamError::Record));
        self.suffix_start = self.consumed;
        Some(result)
    }

    /// Ends the recording and reports a clean delimiter or leftover suffix.
    pub fn finish(&self) -> StreamFinish {
        match self.pending {
            Some(0) => StreamFinish::Complete,
            Some(_) | None => StreamFinish::Incomplete {
                offset: self.suffix_start,
                error: StreamError::Record(records::RecordError::TruncatedRecord),
            },
        }
    }
}

impl core::fmt::Display for StreamError {
    fn fmt(&self, formatter: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        match self {
            Self::EncodedFrameTooLong => {
                formatter.write_str("encoded frame exceeds buffer capacity")
            }
            Self::Cobs(error) => error.fmt(formatter),
            Self::Record(error) => error.fmt(formatter),
        }
    }
}

impl std::error::Error for StreamError {
    fn source(&self) -> Option<&(dyn std::error::Error + 'static)> {
        match self {
            Self::EncodedFrameTooLong => None,
            Self::Cobs(error) => Some(error),
            Self::Record(error) => Some(error),
        }
    }
}
