use sixdof_hil_proto::lockstep::Lockstep;

/// Failure while exchanging a controller command with the lockstep interface.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum AdapterFailure {
    Closed,
    Timeout,
    ClockMismatch { expected: u64, received: u64 },
    FutureAck { expected: u64, received: u64 },
    CommandPending,
    NoPendingCommand,
    TickOverflow,
    Dynamics(sixdof_dynamics::SimError),
}

/// Adapter error that retains the last completed simulation tick.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct AdapterError {
    pub last_completed_tick: u64,
    pub failure: AdapterFailure,
}

/// Connects a local controller fixture to a lockstep exchange.
#[derive(Debug)]
pub struct ControllerAdapter<C> {
    exchange: Lockstep<C>,
    closed: bool,
    responses: u64,
}

impl<C> ControllerAdapter<C> {
    /// Starts an open adapter at the given simulation tick.
    pub const fn new(tick: u64) -> Self {
        Self {
            exchange: Lockstep::new(tick),
            closed: false,
            responses: 0,
        }
    }

    /// Returns whether teardown has closed the adapter.
    pub const fn closed(&self) -> bool {
        self.closed
    }

    /// Returns how many matching acknowledgments released a command.
    pub const fn responses(&self) -> u64 {
        self.responses
    }

    /// Returns the tick of the current lockstep exchange.
    pub const fn tick(&self) -> u64 {
        self.exchange.tick()
    }

    /// Borrows the pending command, if any.
    pub fn pending(&self) -> Option<&C> {
        self.exchange.pending()
    }
}
