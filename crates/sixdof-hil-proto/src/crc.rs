//! CRC-32C checksums for simulation records.

/// Computes CRC-32C (Castagnoli) using the reflected polynomial, an all-ones
/// initial state, and an all-ones final XOR.
pub fn crc32c(bytes: &[u8]) -> u32 {
    const REFLECTED_POLYNOMIAL: u32 = 0x82f6_3b78;
    let mut crc = u32::MAX;
    for &byte in bytes {
        crc ^= u32::from(byte);
        for _ in 0..8 {
            let mask = 0_u32.wrapping_sub(crc & 1);
            crc = (crc >> 1) ^ (REFLECTED_POLYNOMIAL & mask);
        }
    }
    !crc
}
