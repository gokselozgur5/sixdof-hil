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
