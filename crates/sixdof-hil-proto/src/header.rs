//! Version 1 headers begin with one version byte and one kind byte,
//! followed by the eight-byte little-endian simulation tick.

/// The version emitted by the local frame encoder.
pub const WIRE_VERSION: u8 = 1;

/// Size of the version 1 header in bytes.
pub const HEADER_LEN: usize = 10;

/// Record kind values used on the wire.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
#[repr(u8)]
pub enum FrameKind {
    /// A command for a simulation tick.
    Command = 1,
    /// Acknowledgment of a simulation tick.
    Acknowledgment = 2,
}

/// The kind and tick of a version 1 frame.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub struct Header {
    /// The frame kind.
    pub kind: FrameKind,
    /// The simulation tick.
    pub tick: u64,
}

impl Header {
    /// Encodes the version 1 header without framing or checksum.
    pub fn to_bytes(self) -> [u8; HEADER_LEN] {
        let mut bytes = [0; HEADER_LEN];
        bytes[0] = WIRE_VERSION;
        bytes[1] = self.kind as u8;
        bytes[2..].copy_from_slice(&self.tick.to_le_bytes());
        bytes
    }
}
