//! Acknowledgments for simulation ticks.

/// A reply acknowledging the command for a simulation tick.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub struct Ack {
    /// The acknowledged simulation tick.
    pub tick: u64,
}
