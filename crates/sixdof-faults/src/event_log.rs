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

/// Fixed-capacity audit storage that counts dropped records.
#[derive(Clone, Debug, PartialEq, Eq)]
struct EventLog<const CAP: usize> {
    records: [Option<AuditRecord>; CAP],
    len: usize,
    dropped: u64,
}

impl<const CAP: usize> EventLog<CAP> {
    fn new() -> Self {
        Self {
            records: [None; CAP],
            len: 0,
            dropped: 0,
        }
    }

    fn records(&self) -> impl Iterator<Item = AuditRecord> + '_ {
        self.records[..self.len].iter().copied().flatten()
    }

    fn push(&mut self, record: AuditRecord) {
        if self.len == CAP {
            self.dropped = self.dropped.saturating_add(1);
            return;
        }
        self.records[self.len] = Some(record);
        self.len += 1;
    }
}
