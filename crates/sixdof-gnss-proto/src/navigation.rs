//! Navigation values decoded from stored GNSS records.

/// Projection of UBX-NAV-PVT in u-blox F9 HPG 1.30
/// (interface UBX-21046737, section 3.15.13).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct UbxNavPvt {
    /// GPS time of week in milliseconds. This is receiver metadata.
    pub itow_ms: u32,
    /// Receiver fix type code, preserved as transmitted.
    pub fix_type: u8,
    /// The receiver reports a valid fix within its configured limits.
    pub gnss_fix_ok: bool,
    /// The receiver marks longitude, latitude and height as invalid.
    pub invalid_llh: bool,
    /// Longitude in units of 10^-7 degrees.
    pub longitude_e7: i32,
    /// Latitude in units of 10^-7 degrees.
    pub latitude_e7: i32,
    /// Height above the ellipsoid in millimeters.
    pub height_mm: i32,
    /// Height above mean sea level in millimeters.
    pub height_msl_mm: i32,
    /// North, east and down velocity in millimeters per second.
    pub velocity_ned_mm_s: [i32; 3],
}

impl UbxNavPvt {
    /// Decode the fields of a 92-byte NAV-PVT payload.
    pub fn from_payload(payload: &[u8; 92]) -> Self {
        let signed = |offset| {
            i32::from_le_bytes([
                payload[offset],
                payload[offset + 1],
                payload[offset + 2],
                payload[offset + 3],
            ])
        };

        Self {
            itow_ms: u32::from_le_bytes([payload[0], payload[1], payload[2], payload[3]]),
            fix_type: payload[20],
            gnss_fix_ok: payload[21] & 1 != 0,
            invalid_llh: payload[78] & 1 != 0,
            longitude_e7: signed(24),
            latitude_e7: signed(28),
            height_mm: signed(32),
            height_msl_mm: signed(36),
            velocity_ned_mm_s: [signed(48), signed(52), signed(56)],
        }
    }
}
