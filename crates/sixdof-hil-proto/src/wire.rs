//! Strict COBS framing for versioned simulation records.

use crate::header::{Header, HEADER_LEN};
use crate::{cobs, crc::crc32c};
use sixdof_dynamics::SimError;

const CRC_LEN: usize = core::mem::size_of::<u32>();

/// A validated frame or a frame to encode, borrowing its payload.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub struct HilWireFrame<'a> {
    /// The version 1 record header.
    pub header: Header,
    /// The application bytes following the header.
    pub payload: &'a [u8],
}

/// A failure while validating a versioned frame.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum WireError {
    /// A framing, checksum, capacity, or tick error.
    Simulation(SimError),
    /// The received version byte is unsupported.
    UnsupportedVersion(u8),
    /// The received frame kind is undefined.
    UnknownKind(u8),
}

impl From<WireError> for SimError {
    fn from(error: WireError) -> Self {
        match error {
            WireError::Simulation(error) => error,
            WireError::UnsupportedVersion(_) | WireError::UnknownKind(_) => {
                Self::MalformedCobsFrame
            }
        }
    }
}

impl core::fmt::Display for WireError {
    fn fmt(&self, formatter: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        match self {
            Self::Simulation(error) => write!(formatter, "invalid wire frame: {error:?}"),
            Self::UnsupportedVersion(version) => {
                write!(formatter, "unsupported wire version {version}")
            }
            Self::UnknownKind(kind) => write!(formatter, "unknown frame kind {kind}"),
        }
    }
}

impl std::error::Error for WireError {}

impl HilWireFrame<'_> {
    /// Writes the header, payload, and little-endian CRC-32C as one COBS frame.
    ///
    /// Scratch must fit the header, payload, and four-byte checksum. Scratch
    /// may change on error. Output remains unchanged on error and bytes after
    /// the frame remain untouched on success.
    ///
    /// Returns [`SimError::BufferTooSmall`] for insufficient scratch or output.
    pub fn encode_cobs_crc32c(
        &self,
        scratch: &mut [u8],
        out: &mut [u8],
    ) -> Result<usize, SimError> {
        let required = self
            .payload
            .len()
            .checked_add(HEADER_LEN + CRC_LEN)
            .ok_or(SimError::BufferTooSmall)?;
        let record = scratch
            .get_mut(..required)
            .ok_or(SimError::BufferTooSmall)?;
        let (body, trailer) = record.split_at_mut(required - CRC_LEN);
        let (header, payload) = body.split_at_mut(HEADER_LEN);
        header.copy_from_slice(&self.header.to_bytes());
        payload.copy_from_slice(self.payload);
        trailer.copy_from_slice(&crc32c(body).to_le_bytes());
        cobs::encode(record, out).map_err(|_| SimError::BufferTooSmall)
    }
}
