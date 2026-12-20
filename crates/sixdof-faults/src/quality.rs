use sixdof_dynamics::{SimClock, SimError};

/// A recorded observation-quality value at one simulation tick.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct QualityChange {
    pub tick: u64,
    pub quality: f64,
}

/// Looks up a prerecorded quality series on the integer simulation clock.
#[derive(Clone, Copy, Debug)]
pub struct QualityReplay<'a> {
    changes: &'a [QualityChange],
}

impl<'a> QualityReplay<'a> {
    /// Borrows a series of strictly increasing ticks and finite quality values.
    pub fn new(changes: &'a [QualityChange]) -> Result<Self, SimError> {
        let mut previous = None;
        for change in changes {
            if !change.quality.is_finite() {
                return Err(SimError::NonFiniteState);
            }
            if previous.is_some_and(|tick| change.tick <= tick) {
                return Err(SimError::OutOfOrderTick);
            }
            previous = Some(change.tick);
        }
        Ok(Self { changes })
    }

    /// Returns the quality recorded at the latest tick that is not after `clock`.
    ///
    /// The value changes on the recorded tick and is held until the next change.
    /// Returns `None` before the first recorded tick.
    pub fn quality_at(&self, clock: SimClock) -> Option<f64> {
        self.changes
            .iter()
            .rfind(|change| change.tick <= clock.tick)
            .map(|change| change.quality)
    }

    /// Attaches the replayed quality to a copy of `observation`.
    ///
    /// The source observation is left unchanged.
    pub fn annotate<T: Copy>(&self, clock: SimClock, observation: T) -> (T, Option<f64>) {
        (observation, self.quality_at(clock))
    }
}
