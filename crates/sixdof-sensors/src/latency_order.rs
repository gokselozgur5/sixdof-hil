use crate::pvt::PvtSample;

#[derive(Debug, Clone, Copy)]
#[allow(dead_code)]
struct PendingObservation {
    sample: PvtSample,
    measurement_ns: u64,
    deadline_ns: u64,
    sequence: u64,
}

/// Fixed-capacity queue that delivers ready samples by deadline.
///
/// Measurement order stays independent of delivery order.
#[derive(Debug)]
#[allow(dead_code)]
pub struct LatencyOrderQueue<const N: usize> {
    entries: [Option<PendingObservation>; N],
    len: usize,
    next_sequence: u64,
    last_measurement_ns: Option<u64>,
}

impl<const N: usize> LatencyOrderQueue<N> {
    /// Creates an empty queue. A zero-capacity queue is always full.
    pub const fn new() -> Self {
        Self {
            entries: [None; N],
            len: 0,
            next_sequence: 0,
            last_measurement_ns: None,
        }
    }
}
