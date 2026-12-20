//! Localize replay divergence with fixed-size trace blocks.

/// Canonical little-endian state bytes recorded for one tick.
pub const STATE_RECORD_LEN: usize = 128;

/// Version 1 command frame length used by the replay digest fixture.
pub const WIRE_FRAME_LEN: usize = 17;

/// One tick record: state bytes followed by the command wire frame.
pub const TICK_RECORD_LEN: usize = STATE_RECORD_LEN + WIRE_FRAME_LEN;

/// Number of tick records stored in one trace block.
pub const TRACE_BLOCK_TICKS: usize = 4;

/// One recorded replay tick and its canonical bytes.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct TraceTick {
    pub tick: u64,
    pub record: [u8; TICK_RECORD_LEN],
}
