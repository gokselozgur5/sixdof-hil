use sixdof_dynamics::SimClock;

use crate::pvt::{PvtObservation, PvtQueueError, PvtSample};

#[derive(Debug, Clone, Copy)]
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

    /// Enqueues a sample measured at this clock time with the given latency.
    ///
    /// Measurement times may tie but cannot go backward, even after a drain.
    /// Deadlines may arrive out of measurement order. All errors leave the
    /// queue unchanged.
    pub fn push(
        &mut self,
        clock: SimClock,
        sample: PvtSample,
        latency_ns: u64,
    ) -> Result<(), PvtQueueError> {
        if self.len == N {
            return Err(PvtQueueError::Full);
        }
        let measurement_ns = clock.time_ns;
        if self
            .last_measurement_ns
            .is_some_and(|last| measurement_ns < last)
        {
            return Err(PvtQueueError::MeasurementOutOfOrder);
        }
        let deadline_ns = measurement_ns
            .checked_add(latency_ns)
            .ok_or(PvtQueueError::DeadlineOverflow)?;
        let Some(slot) = self.entries.iter().position(Option::is_none) else {
            return Err(PvtQueueError::Full);
        };
        self.entries[slot] = Some(PendingObservation {
            sample,
            measurement_ns,
            deadline_ns,
            sequence: self.next_sequence,
        });
        self.len += 1;
        self.next_sequence = self.next_sequence.wrapping_add(1);
        self.last_measurement_ns = Some(measurement_ns);
        Ok(())
    }

    /// Removes the ready sample with the earliest deadline.
    ///
    /// Tied deadlines keep insertion order. Source measurement timestamps are
    /// copied through unchanged. Delivery time is the consumer clock.
    pub fn pop_ready(&mut self, clock: SimClock) -> Option<PvtObservation> {
        let mut best: Option<(usize, PendingObservation)> = None;
        for (index, entry) in self.entries.iter().enumerate() {
            let Some(pending) = *entry else {
                continue;
            };
            let take = match best {
                None => true,
                Some((_, current)) => {
                    (pending.deadline_ns, pending.sequence)
                        < (current.deadline_ns, current.sequence)
                }
            };
            if take {
                best = Some((index, pending));
            }
        }
        let (index, pending) = best?;
        if pending.deadline_ns > clock.time_ns {
            return None;
        }
        self.entries[index] = None;
        self.len -= 1;
        Some(PvtObservation {
            sample: pending.sample,
            measurement_ns: pending.measurement_ns,
            deadline_ns: pending.deadline_ns,
            delivery_ns: clock.time_ns,
        })
    }
}

impl<const N: usize> Default for LatencyOrderQueue<N> {
    fn default() -> Self {
        Self::new()
    }
}
