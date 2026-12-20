use sixdof_dynamics::{SimClock, SimError};

/// A recorded quality annotation at one simulation tick.
///
/// `quality` is `None` when the sample is missing. `Some(0.0)` is an
/// explicit poor-quality value and is not a gap.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct QualityAnnotation {
    pub tick: u64,
    pub quality: Option<f64>,
}

/// Looks up a prerecorded annotation series that may contain gaps.
#[derive(Clone, Copy, Debug)]
pub struct QualityGapReplay<'a> {
    annotations: &'a [QualityAnnotation],
}

impl<'a> QualityGapReplay<'a> {
    /// Borrows a series of strictly increasing ticks.
    ///
    /// A present quality value must be finite. A missing sample is allowed.
    pub fn new(annotations: &'a [QualityAnnotation]) -> Result<Self, SimError> {
        let mut previous = None;
        for annotation in annotations {
            if annotation
                .quality
                .is_some_and(|quality| !quality.is_finite())
            {
                return Err(SimError::NonFiniteState);
            }
            if previous.is_some_and(|tick| annotation.tick <= tick) {
                return Err(SimError::OutOfOrderTick);
            }
            previous = Some(annotation.tick);
        }
        Ok(Self { annotations })
    }

    /// Returns the quality of the latest annotation that is not after `clock`.
    ///
    /// A valid value is held until the next annotation. A gap stays unknown
    /// until the next valid record. Returns `None` before the first annotation.
    pub fn quality_at(&self, clock: SimClock) -> Option<f64> {
        self.annotations
            .iter()
            .rfind(|annotation| annotation.tick <= clock.tick)
            .and_then(|annotation| annotation.quality)
    }

    /// Attaches the replayed quality to a copy of `observation`.
    ///
    /// The source observation log is left unchanged.
    pub fn annotate<T: Copy>(&self, clock: SimClock, observation: T) -> (T, Option<f64>) {
        (observation, self.quality_at(clock))
    }
}
