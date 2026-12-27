//! Runs a scenario and owns every rule of the recording format.
use crate::scenario::{DemoScenario, OutageMode};
use serde::Serialize;

pub const RECORDING_FORMAT: &str = "sixdof-demo-recording/1";

#[derive(Debug, Serialize)]
pub struct Recording {
    pub format: &'static str,
    pub scenario: String,
    pub dt_ns: u64,
    pub end_reason: &'static str,
    pub notes: [&'static str; 7],
    pub faults: Vec<FaultSpan>,
    pub truth: Vec<TruthRow>,
    pub gnss: Vec<GnssRow>,
}

#[derive(Debug, Serialize)]
pub struct TruthRow {
    pub t_ns: u64,
    pub pos_ned: [f64; 3],
    pub vel_ned: [f64; 3],
    pub wind_ned: [f64; 3],
}

#[derive(Debug, Serialize)]
pub struct GnssRow {
    pub t_ns: u64,
    pub status: &'static str,
    pub pos_ned: Option<[f64; 3]>,
    pub offset_ned: [f64; 3],
    pub truth_pos_ned: [f64; 3],
}

#[derive(Debug, Serialize)]
pub struct FaultSpan {
    pub kind: &'static str,
    pub start_ns: u64,
    pub end_ns: u64,
}

const NOTES: [&str; 7] = [
    "Vehicle: an unpowered, uncontrolled rigid body with drag only. No lift, thrust, controller or autopilot. No torque acts, so the attitude stays at its initial value.",
    "Wind: horizontal wind interpolated linearly between height layers. No gusts or turbulence.",
    "Air density: ISA standard atmosphere.",
    "GNSS: the true position sampled at a fixed rate, with no noise and no latency. No satellites, signals or receiver are modeled.",
    "Jamming is represented by a scripted outage: fixes are withheld, or the last fix is repeated, during the interval. No signal power is modeled.",
    "Spoofing is represented by a scripted position offset that grows linearly during the interval and is removed at its end. No pseudorange or receiver tracking is modeled.",
    "Nothing consumes the GNSS output. There is no estimator or controller, so the faults do not change the flight path.",
];

/// Outages and then ramps, in file order.
fn fault_spans(s: &DemoScenario) -> Vec<FaultSpan> {
    let span = |kind, start: u64, end: u64| FaultSpan {
        kind,
        start_ns: start.saturating_mul(s.time_step_ns),
        end_ns: end.saturating_mul(s.time_step_ns),
    };
    let outages = s.outage.iter().map(|o| match o.mode {
        OutageMode::Unavailable => span("outage_unavailable", o.start_tick, o.end_tick),
        OutageMode::HoldLast => span("outage_hold_last", o.start_tick, o.end_tick),
    });
    let ramps = s.position_ramp.iter();
    let ramps = ramps.map(|r| span("position_ramp", r.start_tick, r.end_tick));
    outages.chain(ramps).collect()
}
