//! The demo scenario file: flat TOML with intervals in simulation ticks.
use crate::DemoError;
use serde::Deserialize;
use sixdof_env::WindLayer;
use sixdof_faults::{ObservationRule, ReplayGap, TickInterval};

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

/// Decodes and checks a scenario. Physical values are checked where used.
pub fn from_toml(input: &str) -> Result<DemoScenario, DemoError> {
    let s: DemoScenario = toml::from_str(input).map_err(DemoError::Toml)?;
    let check = |ok: bool, reason| ok.then_some(()).ok_or(DemoError::Scenario(reason));
    let allowed = |c: u8| c.is_ascii_lowercase() || c.is_ascii_digit() || c == b'-';
    let named = (1..=64).contains(&s.name.len()) && s.name.bytes().all(allowed);
    check(named, "name must be 1 to 64 of a-z, 0-9 and -")?;
    let periods = [s.record_every_ticks, s.gnss_period_ticks];
    let positive = s.time_step_ns > 0 && s.duration_ticks > 0 && !periods.contains(&0);
    check(positive, "time step, duration and periods must be positive")?;
    let bounded = periods.iter().all(|p| s.duration_ticks / p <= 50_000);
    check(bounded, "more than 50000 rows")?;
    let fits = [s.gnss_period_ticks, s.duration_ticks]
        .iter()
        .all(|ticks| ticks.checked_mul(s.time_step_ns).is_some());
    check(fits, "time in nanoseconds overflows")?;
    let outages = s.outage.iter().map(|o| (o.start_tick, o.end_tick));
    let mut ranges = outages.chain(s.position_ramp.iter().map(|r| (r.start_tick, r.end_tick)));
    let ordered = ranges.all(|(start, end)| start < end);
    check(ordered, "interval must end after its start")?;
    check(!s.wind.is_empty(), "at least one wind layer is required")?;
    Ok(s)
}

impl DemoScenario {
    /// The wind table in the library type.
    pub fn wind_layers(&self) -> Vec<WindLayer> {
        let layer = |w: &WindConfig| WindLayer {
            height_agl_m: w.height_agl_m,
            north_m_s: w.north_m_s,
            east_m_s: w.east_m_s,
        };
        self.wind.iter().map(layer).collect()
    }

    /// The outages as replay rules, in file order.
    pub fn outage_rules(&self) -> Result<Vec<ObservationRule<ReplayGap>>, DemoError> {
        let rule = |o: &OutageConfig| {
            let interval = TickInterval::new(o.start_tick, o.end_tick)
                .map_err(|_| DemoError::Scenario("interval must end after its start"))?;
            let replacement = match o.mode {
                OutageMode::Unavailable => ReplayGap::Unavailable,
                OutageMode::HoldLast => ReplayGap::HoldLast,
            };
            Ok(ObservationRule {
                interval,
                replacement,
            })
        };
        self.outage.iter().map(rule).collect()
    }
}
