use sixdof_dynamics::{body_to_ned, RigidBody6Dof, SimClock, SimError};

/// Ideal position and velocity in local north/east/down coordinates.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct PvtSample {
    /// Position in meters.
    pub position_ned: [f64; 3],
    /// Velocity in meters per second.
    pub velocity_ned: [f64; 3],
}

/// Samples the current simulated state.
///
/// Returns an error for a non-finite position or an invalid velocity or attitude.
pub fn ideal_pvt(state: &RigidBody6Dof) -> Result<PvtSample, SimError> {
    if !state.pos_ned.into_iter().all(f64::is_finite) {
        return Err(SimError::NonFiniteState);
    }
    Ok(PvtSample {
        position_ned: state.pos_ned,
        velocity_ned: body_to_ned(state.quat_nb, state.vel_b)?,
    })
}

/// A sample delivered on the simulation clock.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct PvtObservation {
    pub sample: PvtSample,
    pub measurement_ns: u64,
    pub deadline_ns: u64,
    pub delivery_ns: u64,
}

/// A rejected insertion into a PVT queue.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum PvtQueueError {
    Full,
    DeadlineOverflow,
    MeasurementOutOfOrder,
    DeadlineOutOfOrder,
}

impl std::fmt::Display for PvtQueueError {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.write_str(match self {
            Self::Full => "PVT queue is full",
            Self::DeadlineOverflow => "PVT deadline exceeds the simulation clock range",
            Self::MeasurementOutOfOrder => "PVT measurement precedes the last accepted measurement",
            Self::DeadlineOutOfOrder => "PVT deadline precedes a queued deadline",
        })
    }
}

impl std::error::Error for PvtQueueError {}

#[derive(Debug, Clone, Copy)]
struct PendingPvt {
    sample: PvtSample,
    measurement_ns: u64,
    deadline_ns: u64,
}

/// A fixed-capacity FIFO for delayed PVT samples.
#[derive(Debug)]
pub struct PvtQueue<const N: usize> {
    entries: [Option<PendingPvt>; N],
    head: usize,
    len: usize,
}

impl<const N: usize> PvtQueue<N> {
    /// Creates an empty queue. A zero-capacity queue is always full.
    pub const fn new() -> Self {
        Self {
            entries: [None; N],
            head: 0,
            len: 0,
        }
    }

    /// Removes the oldest sample if its deadline has been reached.
    pub fn pop_ready(&mut self, clock: SimClock) -> Option<PvtObservation> {
        let pending = (*self.entries.get(self.head)?)?;
        if pending.deadline_ns > clock.time_ns {
            return None;
        }

        self.entries[self.head] = None;
        self.head = (self.head + 1) % N;
        self.len -= 1;
        Some(PvtObservation {
            sample: pending.sample,
            measurement_ns: pending.measurement_ns,
            deadline_ns: pending.deadline_ns,
            delivery_ns: clock.time_ns,
        })
    }
}
