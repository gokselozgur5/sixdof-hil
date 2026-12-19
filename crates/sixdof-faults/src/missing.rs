use crate::{FaultClock, ObservationRule};
use sixdof_dynamics::{SimClock, SimError};
use sixdof_sensors::PvtObservation;

/// How to replace a recorded observation during a scripted interval.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum ReplayGap {
    Unavailable,
    HoldLast,
}

/// Availability of a navigation observation at the current replay tick.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum ReplayObservation {
    Unavailable,
    Stale(PvtObservation),
    Fresh(PvtObservation),
}

/// Applies a fault script to recorded navigation observations in tick order.
#[derive(Debug)]
pub struct NavigationReplay<'a> {
    script: FaultClock<'a, ReplayGap>,
    last_fresh: Option<PvtObservation>,
    last_tick: Option<u64>,
}

impl<'a> NavigationReplay<'a> {
    /// Starts a replay without any previously delivered observation.
    pub fn new(rules: &'a [ObservationRule<ReplayGap>]) -> Self {
        Self {
            script: FaultClock::new(rules),
            last_fresh: None,
            last_tick: None,
        }
    }

    /// Reads one replay tick. Blank ticks and suppressed records do not refresh
    /// the held observation. A hold without a prior fresh record is unavailable.
    ///
    /// Returns [SimError::OutOfOrderTick] for repeated or decreasing ticks,
    /// leaving replay state unchanged.
    pub fn observe(
        &mut self,
        clock: SimClock,
        recorded: Option<&PvtObservation>,
    ) -> Result<ReplayObservation, SimError> {
        use ReplayObservation::{Fresh, Stale, Unavailable};
        if self.last_tick.is_some_and(|last| clock.tick <= last) {
            return Err(SimError::OutOfOrderTick);
        }
        self.last_tick = Some(clock.tick);
        Ok(match self.script.replacement(clock) {
            Some(ReplayGap::Unavailable) => Unavailable,
            Some(ReplayGap::HoldLast) => self.last_fresh.map_or(Unavailable, Stale),
            None => recorded.copied().map_or(Unavailable, |observation| {
                self.last_fresh = Some(observation);
                Fresh(observation)
            }),
        })
    }
}
