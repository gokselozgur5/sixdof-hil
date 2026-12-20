use sixdof_dynamics::SimError;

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
}
