use crate::TickInterval;

/// A scheduled replay annotation on one channel.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct ReplayAnnotation {
    pub channel: usize,
    pub interval: TickInterval,
}

/// Kind of a replay-annotation transition.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum AuditKind {
    Start,
    End,
    Overlap,
}

/// One bounded audit record.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct AuditRecord {
    pub tick: u64,
    pub channel: usize,
    pub kind: AuditKind,
}
