use serde::{Deserialize, Serialize};

/// Inputs needed to repeat a case against the same scenario.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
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
