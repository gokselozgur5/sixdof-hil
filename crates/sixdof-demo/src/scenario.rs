//! The demo scenario file: flat TOML with intervals in simulation ticks.
use serde::Deserialize;

#[derive(Debug, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct DemoScenario {
    pub name: String,
    pub time_step_ns: u64,
    pub duration_ticks: u64,
    pub record_every_ticks: u64,
    pub mass_kg: f64,
    pub drag_area_m2: f64,
    pub release_height_m: f64,
    pub release_velocity_ned_m_s: [f64; 3],
    pub ground_altitude_m: f64,
    pub gnss_period_ticks: u64,
    pub wind: Vec<WindConfig>,
    #[serde(default)]
    pub outage: Vec<OutageConfig>,
    #[serde(default)]
    pub position_ramp: Vec<RampConfig>,
}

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
