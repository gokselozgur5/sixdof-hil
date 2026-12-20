use crate::TickInterval;
use sixdof_dynamics::{SimClock, SimError};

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

#[derive(Clone, Copy, PartialEq, Eq, PartialOrd, Ord)]
struct EventKey {
    tick: u64,
    rank: u8,
    channel: usize,
    index: usize,
}

#[derive(Clone, Copy)]
struct Scan {
    from: u64,
    to: u64,
    after: Option<EventKey>,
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

/// Replays scheduled annotations and records transitions in a bounded log.
#[derive(Clone, Debug)]
pub struct AnnotationReplay<'a, const CAP: usize> {
    annotations: &'a [ReplayAnnotation],
    log: EventLog<CAP>,
    last_tick: Option<u64>,
}

impl<'a, const CAP: usize> AnnotationReplay<'a, CAP> {
    /// Borrows scheduled annotations. Intervals may overlap.
    pub fn new(annotations: &'a [ReplayAnnotation]) -> Self {
        Self {
            annotations,
            log: EventLog::new(),
            last_tick: None,
        }
    }

    /// Returns stored audit records in emission order.
    pub fn records(&self) -> impl Iterator<Item = AuditRecord> + '_ {
        self.log.records()
    }

    /// Returns how many audit records were dropped because storage was full.
    pub fn dropped(&self) -> u64 {
        self.log.dropped
    }

    /// Records due transitions and returns `reading` unchanged.
    ///
    /// Repeated or decreasing ticks return [SimError::OutOfOrderTick] and
    /// leave the log unchanged.
    pub fn observe<T: Copy>(&mut self, clock: SimClock, reading: T) -> Result<T, SimError> {
        if self.last_tick.is_some_and(|last| clock.tick <= last) {
            return Err(SimError::OutOfOrderTick);
        }
        let from = self.last_tick.map_or(0, |last| last.saturating_add(1));
        self.emit_range(from, clock.tick);
        self.last_tick = Some(clock.tick);
        Ok(reading)
    }

    fn emit_range(&mut self, from: u64, to: u64) {
        let mut after = None;
        while let Some((key, record)) = self.next_event(from, to, after) {
            self.log.push(record);
            after = Some(key);
        }
    }

    fn first_overlap_tick(&self, index: usize) -> Option<u64> {
        let interval = self.annotations[index].interval;
        let mut first = None;
        for (other_index, other) in self.annotations.iter().enumerate() {
            if other_index == index {
                continue;
            }
            let start = interval.start().max(other.interval.start());
            let end = interval.end().min(other.interval.end());
            if start < end {
                first = Some(first.map_or(start, |tick: u64| tick.min(start)));
            }
        }
        first
    }

    fn consider(
        best: &mut Option<(EventKey, AuditRecord)>,
        scan: Scan,
        key: EventKey,
        kind: AuditKind,
    ) {
        if key.tick < scan.from || key.tick > scan.to {
            return;
        }
        if scan.after.is_some_and(|cursor| key <= cursor) {
            return;
        }
        if best.is_none_or(|(current, _)| key < current) {
            *best = Some((
                key,
                AuditRecord {
                    tick: key.tick,
                    channel: key.channel,
                    kind,
                },
            ));
        }
    }

    fn next_event(
        &self,
        from: u64,
        to: u64,
        after: Option<(u64, u8, usize, usize)>,
    ) -> Option<((u64, u8, usize, usize), AuditRecord)> {
        let after = after.map(|(tick, rank, channel, index)| EventKey {
            tick,
            rank,
            channel,
            index,
        });
        let scan = Scan { from, to, after };
        let mut best = None;
        for (index, annotation) in self.annotations.iter().enumerate() {
            let channel = annotation.channel;
            let interval = annotation.interval;
            let start = EventKey {
                tick: interval.start(),
                rank: 1,
                channel,
                index,
            };
            Self::consider(&mut best, scan, start, AuditKind::Start);
            if let Some(tick) = self.first_overlap_tick(index) {
                let overlap = EventKey {
                    tick,
                    rank: 2,
                    channel,
                    index,
                };
                Self::consider(&mut best, scan, overlap, AuditKind::Overlap);
            }
            let end = EventKey {
                tick: interval.end(),
                rank: 0,
                channel,
                index,
            };
            Self::consider(&mut best, scan, end, AuditKind::End);
        }
        best.map(|(key, record)| ((key.tick, key.rank, key.channel, key.index), record))
    }
}
