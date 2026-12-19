//! Framing for stored UBX-NAV-PVT records.

use crate::navigation::UbxNavPvt;

const TAG: [u8; 4] = [0xb5, 0x62, 0x01, 0x07];
const HEADER_LEN: usize = 6;
const PAYLOAD_LEN: u16 = 92;
const CHECKSUM_OFFSET: usize = HEADER_LEN + PAYLOAD_LEN as usize;
const FRAME_LEN: usize = CHECKSUM_OFFSET + 2;

/// Failure to decode a stored UBX-NAV-PVT frame.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum UbxError {
    InvalidHeader,
    InvalidPayloadLength(u16),
    Truncated,
    TrailingBytes,
    ChecksumMismatch,
}

impl std::fmt::Display for UbxError {
    fn fmt(&self, formatter: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        match self {
            Self::InvalidHeader => formatter.write_str("invalid UBX-NAV-PVT header"),
            Self::InvalidPayloadLength(length) => {
                write!(
                    formatter,
                    "UBX-NAV-PVT payload length is {length}, expected {PAYLOAD_LEN}"
                )
            }
            Self::Truncated => formatter.write_str("incomplete UBX-NAV-PVT frame"),
            Self::TrailingBytes => formatter.write_str("bytes after UBX-NAV-PVT frame"),
            Self::ChecksumMismatch => formatter.write_str("UBX-NAV-PVT checksum mismatch"),
        }
    }
}

impl std::error::Error for UbxError {}

/// Decode exactly one complete NAV-PVT frame, verifying CK_A and CK_B.
pub fn decode_nav_pvt(frame: &[u8]) -> Result<UbxNavPvt, UbxError> {
    if !TAG.starts_with(frame.get(..TAG.len()).unwrap_or(frame)) {
        return Err(UbxError::InvalidHeader);
    }
    if frame.len() < HEADER_LEN {
        return Err(UbxError::Truncated);
    }
    let length = u16::from_le_bytes([frame[4], frame[5]]);
    if length != PAYLOAD_LEN {
        return Err(UbxError::InvalidPayloadLength(length));
    }
    if frame.len() < FRAME_LEN {
        return Err(UbxError::Truncated);
    }
    if frame.len() > FRAME_LEN {
        return Err(UbxError::TrailingBytes);
    }
    let (mut a, mut b) = (0u8, 0u8);
    for &byte in &frame[2..CHECKSUM_OFFSET] {
        a = a.wrapping_add(byte);
        b = b.wrapping_add(a);
    }
    if frame[CHECKSUM_OFFSET..] != [a, b] {
        return Err(UbxError::ChecksumMismatch);
    }
    let payload = frame[HEADER_LEN..CHECKSUM_OFFSET].try_into().unwrap();
    Ok(UbxNavPvt::from_payload(payload))
}

/// Incremental NAV-PVT decoder with room for one frame.
pub struct UbxParser {
    pending: [u8; FRAME_LEN],
    len: usize,
}

impl Default for UbxParser {
    fn default() -> Self {
        Self {
            pending: [0; FRAME_LEN],
            len: 0,
        }
    }
}

impl UbxParser {
    /// Consume a chunk and emit each record or malformed NAV-PVT candidate.
    ///
    /// Bytes outside a NAV-PVT candidate are skipped. After a malformed
    /// candidate the decoder searches its suffix for the next header.
    pub fn feed(&mut self, bytes: &[u8], mut emit: impl FnMut(Result<UbxNavPvt, UbxError>)) {
        for &byte in bytes {
            self.pending[self.len] = byte;
            self.len += 1;

            while self.len != 0 {
                let result = decode_nav_pvt(&self.pending[..self.len]);
                match result {
                    Err(UbxError::Truncated) => break,
                    Ok(_) => {
                        self.len = 0;
                        emit(result);
                    }
                    Err(error) => {
                        self.pending.copy_within(1..self.len, 0);
                        self.len -= 1;
                        if error != UbxError::InvalidHeader {
                            emit(result);
                        }
                    }
                }
            }
        }
    }

    /// End the stream and report any incomplete candidate.
    ///
    /// The parser is ready to consume a new stream after this call.
    pub fn finish(&mut self) -> Result<(), UbxError> {
        let truncated = self.len != 0;
        self.reset();
        if truncated {
            Err(UbxError::Truncated)
        } else {
            Ok(())
        }
    }

    /// Discard any buffered input when seeking or restarting a stream.
    pub fn reset(&mut self) {
        self.len = 0;
    }
}
