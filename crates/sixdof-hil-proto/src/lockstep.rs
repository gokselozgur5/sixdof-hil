//! A single pending command on an integer simulation clock.

/// Tracks the current simulation tick and its pending command.
///
/// The command stays available for retransmission until acknowledged.
#[derive(Debug)]
pub struct Lockstep<C> {
    tick: u64,
    pending: Option<C>,
}

impl<C> Lockstep<C> {
    /// Starts an exchange at the given simulation tick with no pending command.
    pub const fn new(tick: u64) -> Self {
        Self {
            tick,
            pending: None,
        }
    }

    /// Returns the tick for the current exchange.
    pub const fn tick(&self) -> u64 {
        self.tick
    }

    /// Borrows the pending command, if any.
    pub const fn pending(&self) -> Option<&C> {
        self.pending.as_ref()
    }
}
