//! Strict COBS framing for versioned simulation records.

use crate::header::Header;
use sixdof_dynamics::SimError;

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
