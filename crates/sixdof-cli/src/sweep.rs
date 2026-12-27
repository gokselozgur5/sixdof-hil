use serde::{Deserialize, Serialize};

/// Inputs needed to repeat a case against the same scenario.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct CaseManifest {
    pub index: u64,
    pub seed: u64,
    pub duration_ns: u64,
}

impl CaseManifest {
    /// Derives a stable seed from the scenario seed and zero-based case index.
    pub fn new(base_seed: u64, index: u64, duration_ns: u64) -> Self {
        let mut seed = base_seed.wrapping_add(index.wrapping_mul(0x9e37_79b9_7f4a_7c15));
        // SplitMix64 finalizer. The odd multipliers preserve distinct indices.
        seed = (seed ^ (seed >> 30)).wrapping_mul(0xbf58_476d_1ce4_e5b9);
        seed = (seed ^ (seed >> 27)).wrapping_mul(0x94d0_49bb_1331_11eb);
        Self {
            index,
            seed: seed ^ (seed >> 31),
            duration_ns,
        }
    }
}

/// Final state of a successful sweep case.
#[derive(Clone, Copy, Debug, PartialEq, Serialize)]
pub struct CaseState {
    pub tick: u64,
    pub time_ns: u64,
    pub position_ned: [f64; 3],
    pub velocity_body: [f64; 3],
}

/// Runs a case using its recorded seed and duration against the original scenario.
pub fn replay_case(
    scenario: &crate::Scenario,
    manifest: CaseManifest,
) -> Result<CaseState, crate::RunError> {
    use crate::{run, RunError, RunFailure, Simulation};
    use sixdof_hil_proto::ack::Ack;

    let mut simulation = Simulation::free_fall(scenario).map_err(|error| RunError {
        last_completed_tick: scenario.clock.tick,
        failure: RunFailure::Dynamics(error),
    })?;
    // Map the high 53 bits to an exactly representable fraction in [0, 1).
    let fraction = (manifest.seed >> 11) as f64 / (1_u64 << 53) as f64;
    simulation.body.vel_b[0] = 2.0 * fraction - 1.0;
    run(&mut simulation, manifest.duration_ns, |tick| {
        Some(Ack { tick })
    })?;
    Ok(CaseState {
        tick: simulation.clock.tick,
        time_ns: simulation.clock.time_ns,
        position_ned: simulation.body.pos_ned,
        velocity_body: simulation.body.vel_b,
    })
}
