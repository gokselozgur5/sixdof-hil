//! Runs a scenario and owns every rule of the recording format.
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
