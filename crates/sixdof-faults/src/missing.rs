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
