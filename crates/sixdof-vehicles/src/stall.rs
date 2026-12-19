use crate::WingTable;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum StallError {
    InvalidInterval,
    InsufficientAttackCoverage,
}

/// Pre-stall and post-stall tables with a shared sideslip domain.
#[derive(Clone, Debug, PartialEq)]
pub struct StallBlend {
    pre: WingTable,
    post: WingTable,
    interval_rad: [f64; 2],
}

impl StallBlend {
    /// Sets the start and end magnitudes of attack in radians.
    /// The width must be strictly positive. Both tables must reach the end.
    pub fn new(
        pre: WingTable,
        post: WingTable,
        interval_rad: [f64; 2],
    ) -> Result<Self, StallError> {
        let [start, end] = interval_rad;
        if !(start >= 0.0 && start < end && end.is_finite()) {
            return Err(StallError::InvalidInterval);
        }
        if end > pre.knots().0[0].min(post.knots().0[0]) {
            return Err(StallError::InsufficientAttackCoverage);
        }
        Ok(Self {
            pre,
            post,
            interval_rad,
        })
    }
}
