//! The demo scenario file: flat TOML with intervals in simulation ticks.
use serde::Deserialize;

#[derive(Debug, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct WindConfig {
    pub height_agl_m: f64,
    pub north_m_s: f64,
    pub east_m_s: f64,
}

#[derive(Clone, Copy, Debug, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum OutageMode {
    Unavailable,
    HoldLast,
}

#[derive(Debug, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct OutageConfig {
    pub start_tick: u64,
    pub end_tick: u64,
    pub mode: OutageMode,
}

#[derive(Debug, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct RampConfig {
    pub start_tick: u64,
    pub end_tick: u64,
    pub rate_ned_m_s: [f64; 3],
}
