use crate::TickInterval;
use sixdof_dynamics::{SimClock, SimError};

/// A scripted offset on a reported position that grows linearly while active.
///
/// It models no pseudorange, signal or receiver.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct PositionRamp {
    pub interval: TickInterval,
    pub rate_ned_m_s: [f64; 3],
}

impl PositionRamp {
    /// Returns the offset in meters, which is zero outside the interval.
    ///
    /// A non-finite rate or result returns [SimError::NonFiniteState].
    pub fn offset_ned(&self, clock: SimClock) -> Result<[f64; 3], SimError> {
        let elapsed_s = if self.interval.contains(clock.tick) {
            (clock.tick - self.interval.start()) as f64 * clock.dt_ns as f64 * 1e-9
        } else {
            0.0
        };
        let offset = self.rate_ned_m_s.map(|rate| rate * elapsed_s);
        // A non-finite rate stays non-finite even when multiplied by zero.
        if !offset.into_iter().all(f64::is_finite) {
            return Err(SimError::NonFiniteState);
        }
        Ok(offset)
    }
}
