use sixdof_hil_proto::{
    ack::Ack,
    lockstep::{Lockstep, LockstepError},
};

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

    /// Captures the pending command and lockstep counters.
    pub fn capture_exchange(&self) -> crate::checkpoint::ExchangeSnapshot<C>
    where
        C: Clone,
    {
        crate::checkpoint::ExchangeSnapshot {
            tick: self.tick(),
            pending: self.pending().cloned(),
            closed: self.closed,
            responses: self.responses,
        }
    }

    /// Restores a lockstep exchange, including a pending command.
    pub fn restore_exchange(snapshot: crate::checkpoint::ExchangeSnapshot<C>) -> Self {
        let mut adapter = Self {
            exchange: Lockstep::new(snapshot.tick),
            closed: snapshot.closed,
            responses: snapshot.responses,
        };
        if let Some(command) = snapshot.pending {
            if !snapshot.closed {
                let _ = adapter.exchange.queue(command);
            }
        }
        adapter
    }

    fn fail(&self, failure: AdapterFailure) -> AdapterError {
        AdapterError {
            last_completed_tick: self.tick(),
            failure,
        }
    }

    fn map_lockstep(&self, error: LockstepError) -> AdapterError {
        let failure = match error {
            LockstepError::CommandPending => AdapterFailure::CommandPending,
            LockstepError::FutureAck { expected, received } => {
                AdapterFailure::FutureAck { expected, received }
            }
            LockstepError::NoPendingCommand => AdapterFailure::NoPendingCommand,
            LockstepError::TickOverflow => AdapterFailure::TickOverflow,
        };
        self.fail(failure)
    }

    /// Queues a fixture command for the current tick.
    pub fn issue(&mut self, command: C) -> Result<(), AdapterError> {
        if self.closed {
            return Err(self.fail(AdapterFailure::Closed));
        }
        match self.exchange.queue(command) {
            Ok(()) => Ok(()),
            Err(error) => Err(self.map_lockstep(error)),
        }
    }

    /// Applies one acknowledgment. Stale replies return `Ok(None)`.
    ///
    /// A matching reply releases exactly one command and counts one response.
    pub fn accept(&mut self, ack: Ack) -> Result<Option<C>, AdapterError> {
        if self.closed {
            return Err(self.fail(AdapterFailure::Closed));
        }
        match self.exchange.acknowledge(ack) {
            Ok(Some(command)) => {
                self.responses = self.responses.saturating_add(1);
                Ok(Some(command))
            }
            Ok(None) => Ok(None),
            Err(error) => Err(self.map_lockstep(error)),
        }
    }

    /// Fails the pending exchange without advancing the tick.
    pub fn timeout(&self) -> AdapterError {
        if self.closed {
            return self.fail(AdapterFailure::Closed);
        }
        if self.pending().is_none() {
            return self.fail(AdapterFailure::NoPendingCommand);
        }
        self.fail(AdapterFailure::Timeout)
    }

    /// Advances the simulation only after one matching acknowledgment.
    pub fn complete_step(
        &mut self,
        simulation: &mut crate::Simulation,
        reply: Option<Ack>,
    ) -> Result<Option<C>, AdapterError> {
        if self.closed {
            return Err(self.fail(AdapterFailure::Closed));
        }
        if simulation.clock.tick != self.tick() {
            return Err(self.fail(AdapterFailure::ClockMismatch {
                expected: self.tick(),
                received: simulation.clock.tick,
            }));
        }
        let Some(ack) = reply else {
            return Err(self.timeout());
        };
        if ack.tick != self.tick() {
            return self.accept(ack);
        }
        if self.pending().is_none() {
            return Err(self.fail(AdapterFailure::NoPendingCommand));
        }
        if self.tick() == u64::MAX {
            return Err(self.fail(AdapterFailure::TickOverflow));
        }
        if let Err(error) = simulation.step() {
            return Err(self.fail(AdapterFailure::Dynamics(error)));
        }
        self.accept(ack)
    }

    /// Drops any pending command and closes the adapter without advancing.
    pub fn teardown(&mut self) -> Result<(), AdapterError> {
        if self.closed {
            return Err(self.fail(AdapterFailure::Closed));
        }
        self.exchange = Lockstep::new(self.tick());
        self.closed = true;
        Ok(())
    }
}
