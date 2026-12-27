use sixdof_dynamics::{MassProperties, RigidBody6Dof, SimClock, SimError, Snapshot, Wrench};

use crate::Scenario;

/// Clock and body captured from a simulation.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct SimulationSnapshot {
    pub clock: SimClock,
    pub body: RigidBody6Dof,
}

/// State and mass properties for a deterministic free-fall simulation.
#[derive(Clone, Debug)]
pub struct Simulation {
    pub clock: SimClock,
    pub body: RigidBody6Dof,
    mass: MassProperties,
}

impl Simulation {
    /// Initializes a stationary unit body at the scenario's starting time.
    pub fn free_fall(scenario: &Scenario) -> Result<Self, SimError> {
        Ok(Self {
            clock: scenario.clock,
            body: RigidBody6Dof {
                pos_ned: [0.0; 3],
                vel_b: [0.0; 3],
                quat_nb: [1.0, 0.0, 0.0, 0.0],
                omega_b: [0.0; 3],
            },
            mass: MassProperties::new(1.0, [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]])?,
        })
    }

    /// Advances the body and clock together under constant NED gravity.
    pub fn step(&mut self) -> Result<(), SimError> {
        self.body.step(
            &mut self.clock,
            &self.mass,
            Wrench {
                force_b: [0.0; 3],
                torque_b: [0.0; 3],
            },
            [0.0, 0.0, 9.81],
        )
    }

    /// Captures the current clock and rigid-body state.
    pub fn snapshot(&self) -> SimulationSnapshot {
        SimulationSnapshot {
            clock: self.clock,
            body: self.body,
        }
    }

    /// Restores a free-fall body from a captured clock and state.
    ///
    /// The pair is checked by [Snapshot::new] and kept bit for bit. A zero
    /// step returns [SimError::InvalidStepSize], an inconsistent tick and time
    /// [SimError::OutOfOrderTick], a non-finite body value
    /// [SimError::NonFiniteState] and a zero quaternion
    /// [SimError::QuaternionDegenerate].
    pub fn restore(snapshot: SimulationSnapshot) -> Result<Self, SimError> {
        let (body, clock) = Snapshot::new(snapshot.body, snapshot.clock)?.restore();
        Ok(Self {
            clock,
            body,
            mass: MassProperties::new(1.0, [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]])?,
        })
    }
}
