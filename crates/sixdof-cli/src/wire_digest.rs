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

/// One fixed-capacity block of consecutive replay ticks.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct TraceBlock {
    pub index: usize,
    pub ticks: [Option<TraceTick>; TRACE_BLOCK_TICKS],
    pub len: usize,
}

/// Packs a tick history into consecutive fixed-size blocks.
pub fn pack_trace_blocks(ticks: &[TraceTick]) -> Vec<TraceBlock> {
    ticks
        .chunks(TRACE_BLOCK_TICKS)
        .enumerate()
        .map(|(index, chunk)| {
            let mut block_ticks = [None; TRACE_BLOCK_TICKS];
            for (slot, tick) in chunk.iter().copied().enumerate() {
                block_ticks[slot] = Some(tick);
            }
            TraceBlock {
                index,
                ticks: block_ticks,
                len: chunk.len(),
            }
        })
        .collect()
}

/// First block and tick where two replay histories diverge.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct TraceMismatch {
    pub block: usize,
    pub tick: u64,
}

fn first_slot_mismatch(left: &TraceBlock, right: &TraceBlock) -> Option<u64> {
    let slots = left.len.max(right.len);
    for slot in 0..slots {
        match (left.ticks[slot], right.ticks[slot]) {
            (Some(a), Some(b)) if a == b => {}
            (Some(a), _) => return Some(a.tick),
            (_, Some(b)) => return Some(b.tick),
            (None, None) => {}
        }
    }
    None
}

/// Locates the first mismatched block and tick between two histories.
///
/// Equal prefixes with different lengths are a mismatch at the first extra tick.
pub fn locate_divergence(baseline: &[TraceTick], candidate: &[TraceTick]) -> Option<TraceMismatch> {
    let left = pack_trace_blocks(baseline);
    let right = pack_trace_blocks(candidate);
    let shared = left.len().min(right.len());
    for index in 0..shared {
        if left[index] != right[index] {
            let tick = first_slot_mismatch(&left[index], &right[index])
                .expect("unequal blocks differ in at least one slot");
            return Some(TraceMismatch { block: index, tick });
        }
    }
    if baseline.len() == candidate.len() {
        return None;
    }
    let extra = if baseline.len() > candidate.len() {
        baseline[candidate.len()]
    } else {
        candidate[baseline.len()]
    };
    Some(TraceMismatch {
        block: extra_block_index(baseline.len().min(candidate.len())),
        tick: extra.tick,
    })
}

fn extra_block_index(shared_len: usize) -> usize {
    shared_len / TRACE_BLOCK_TICKS
}
