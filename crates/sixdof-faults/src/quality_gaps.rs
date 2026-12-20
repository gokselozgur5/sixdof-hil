use sixdof_dynamics::SimError;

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
            if annotation.quality.is_some_and(|quality| !quality.is_finite()) {
                return Err(SimError::NonFiniteState);
            }
            if previous.is_some_and(|tick| annotation.tick <= tick) {
                return Err(SimError::OutOfOrderTick);
            }
            previous = Some(annotation.tick);
        }
        Ok(Self { annotations })
    }
}
