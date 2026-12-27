//! Scripted faults for offline simulation.

#![forbid(unsafe_code)]

use sixdof_dynamics::{SimClock, SimError};

/// Applies a fault to a caller-owned simulation observation.
pub trait FaultInjector<Target> {
    fn apply(&mut self, clock: SimClock, target: &mut Target) -> Result<(), SimError>;
}

mod event_log;
pub use event_log::{AnnotationReplay, AuditKind, AuditRecord, ReplayAnnotation};

mod faultclock;
pub use faultclock::{FaultClock, InvalidTickRange, ObservationRule, TickInterval};

mod missing;
pub use missing::{NavigationReplay, ReplayGap, ReplayObservation};

mod freeze;
pub use freeze::{SensorFault, SensorReplay, TimedReading};

mod position_ramp;
pub use position_ramp::PositionRamp;

mod quality;
pub use quality::{QualityChange, QualityReplay};

mod quality_gaps;
pub use quality_gaps::{QualityAnnotation, QualityGapReplay};
