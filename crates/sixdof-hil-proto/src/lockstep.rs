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

    /// Queues a command for the current tick.
    ///
    /// # Errors
    ///
    /// Returns [`LockstepError::CommandPending`] if a command is already pending.
    pub fn queue(&mut self, command: C) -> Result<(), LockstepError> {
        if self.pending.is_some() {
            return Err(LockstepError::CommandPending);
        }
        self.pending = Some(command);
        Ok(())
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

/// An exchange operation that could not be completed.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum LockstepError {
    /// The current tick already has a pending command.
    CommandPending,
    /// The reply tick is later than the current simulation tick.
    FutureAck { expected: u64, received: u64 },
    /// A matching acknowledgment arrived before a command was queued.
    NoPendingCommand,
    /// Advancing the simulation tick would overflow.
    TickOverflow,
}

impl core::fmt::Display for LockstepError {
    fn fmt(&self, formatter: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        match self {
            Self::CommandPending => formatter.write_str("a command is already pending"),
            Self::FutureAck { expected, received } => {
                write!(
                    formatter,
                    "acknowledgment tick {received} exceeds current tick {expected}"
                )
            }
            Self::NoPendingCommand => formatter.write_str("no command is pending"),
            Self::TickOverflow => formatter.write_str("simulation tick overflow"),
        }
    }
}

impl std::error::Error for LockstepError {}
