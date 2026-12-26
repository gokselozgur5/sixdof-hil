//! Strict COBS framing for versioned simulation records.

use crate::header::{FrameKind, Header, HEADER_LEN, WIRE_VERSION};
use crate::{cobs, crc::crc32c, records};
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
            Self::Simulation(error) => write!(formatter, "invalid wire frame: {error}"),
            Self::UnsupportedVersion(version) => {
                write!(formatter, "unsupported wire version {version}")
            }
            Self::UnknownKind(kind) => write!(formatter, "unknown frame kind {kind}"),
        }
    }
}

impl std::error::Error for WireError {
    fn source(&self) -> Option<&(dyn std::error::Error + 'static)> {
        match self {
            Self::Simulation(error) => Some(error),
            Self::UnsupportedVersion(_) | Self::UnknownKind(_) => None,
        }
    }
}

impl HilWireFrame<'_> {
    /// Returns the worst-case encoded length for a payload of `payload_len` bytes.
    ///
    /// The bound covers the version 1 header, CRC-32C trailer, COBS overhead,
    /// and the terminating zero delimiter. Callers can size the output buffer
    /// before assembling the record.
    ///
    /// Returns [`SimError::BufferTooSmall`] if the length overflows `usize`.
    pub fn max_encoded_len(payload_len: usize) -> Result<usize, SimError> {
        let record_len = payload_len
            .checked_add(HEADER_LEN + CRC_LEN)
            .ok_or(SimError::BufferTooSmall)?;
        cobs::max_encoded_len(record_len).map_err(|_| SimError::BufferTooSmall)
    }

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

impl<'a> HilWireFrame<'a> {
    /// Validates one complete COBS frame for exactly the expected tick.
    ///
    /// Scratch holds the decoded record, including its checksum, and may
    /// change on error. The returned payload borrows scratch.
    ///
    /// Returns a typed error for invalid framing, checksum, header, kind,
    /// version, or tick, or for insufficient scratch space.
    pub fn decode_cobs_crc32c(
        frame: &[u8],
        expected_tick: u64,
        scratch: &'a mut [u8],
    ) -> Result<Self, WireError> {
        use WireError::Simulation;

        let length = cobs::decode(frame, scratch).map_err(|error| match error {
            cobs::CobsError::MalformedRecord => Simulation(SimError::MalformedCobsFrame),
            _ => Simulation(SimError::BufferTooSmall),
        })?;
        if length < HEADER_LEN + CRC_LEN {
            return Err(Simulation(SimError::BufferTooSmall));
        }
        let body = records::decode(&scratch[..length])
            .map_err(|_| Simulation(SimError::Crc32cMismatch))?;
        if body[0] != WIRE_VERSION {
            return Err(WireError::UnsupportedVersion(body[0]));
        }
        let kind = match body[1] {
            1 => FrameKind::Command,
            2 => FrameKind::Acknowledgment,
            other => return Err(WireError::UnknownKind(other)),
        };
        let mut tick_bytes = [0; 8];
        tick_bytes.copy_from_slice(&body[2..HEADER_LEN]);
        let tick = u64::from_le_bytes(tick_bytes);
        if tick != expected_tick {
            return Err(Simulation(SimError::OutOfOrderTick));
        }
        Ok(Self {
            header: Header { kind, tick },
            payload: &body[HEADER_LEN..],
        })
    }
}
