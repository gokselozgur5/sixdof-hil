//! Runs a scenario and owns every rule of the recording format.
use crate::scenario::{DemoScenario, OutageMode, RampConfig};
use crate::DemoError::{self, Dynamics, Wind};
use crate::{step_drag_body, DragBody};
use serde::Serialize;
use sixdof_dynamics::{RigidBody6Dof, SimClock};
use sixdof_env::WindProfile;
use sixdof_faults::{
    FaultInjector, NavigationReplay, PositionRamp, ReplayObservation, TickInterval,
};
use sixdof_sensors::{ideal_pvt, PvtObservation, PvtSample, PvtSensor, SensorModel};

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

/// The position ramps in file order.
fn ramps(s: &DemoScenario) -> Result<Vec<PositionRamp>, DemoError> {
    let invalid = |_| DemoError::Scenario("interval must end after its start");
    let ramp = |r: &RampConfig| {
        let interval = TickInterval::new(r.start_tick, r.end_tick).map_err(invalid)?;
        let rate_ned_m_s = r.rate_ned_m_s;
        Ok(PositionRamp {
            interval,
            rate_ned_m_s,
        })
    };
    s.position_ramp.iter().map(ramp).collect()
}

/// The state and clock at the moment of release.
fn release(s: &DemoScenario) -> (RigidBody6Dof, SimClock) {
    let state = RigidBody6Dof {
        pos_ned: [0.0, 0.0, -s.release_height_m],
        vel_b: s.release_velocity_ned_m_s,
        quat_nb: [1.0, 0.0, 0.0, 0.0],
        omega_b: [0.0; 3],
    };
    let clock = SimClock {
        tick: 0,
        time_ns: 0,
        dt_ns: s.time_step_ns,
    };
    (state, clock)
}

fn gnss_sensor(s: &DemoScenario, start: SimClock) -> Result<PvtSensor, DemoError> {
    let period = std::num::NonZeroU64::new(s.gnss_period_ticks.saturating_mul(s.time_step_ns));
    let period = period.ok_or(DemoError::Scenario("GNSS period must be positive"))?;
    Ok(PvtSensor::new(period, 0, start))
}

fn truth_row(
    t_ns: u64,
    state: &RigidBody6Dof,
    wind: &WindProfile<'_>,
) -> Result<TruthRow, DemoError> {
    let pvt = ideal_pvt(state).map_err(Dynamics)?;
    let (pos_ned, vel_ned) = (pvt.position_ned, pvt.velocity_ned);
    let wind_ned = wind.sample_ned(-pos_ned[2]).map_err(Wind)?;
    Ok(TruthRow {
        t_ns,
        pos_ned,
        vel_ned,
        wind_ned,
    })
}

/// One GNSS epoch: the ramps are applied first, then availability is decided.
fn gnss_row(
    clock: SimClock,
    mut sample: PvtSample,
    ramps: &mut [PositionRamp],
    replay: &mut NavigationReplay<'_>,
) -> Result<GnssRow, DemoError> {
    let (t_ns, truth_pos_ned) = (clock.time_ns, sample.position_ned);
    let mut offset_ned = [0.0; 3];
    for ramp in ramps {
        let offset = ramp.offset_ned(clock).map_err(Dynamics)?;
        offset_ned = std::array::from_fn(|i| offset_ned[i] + offset[i]);
        ramp.apply(clock, &mut sample).map_err(Dynamics)?;
    }
    let observed = PvtObservation {
        sample,
        measurement_ns: t_ns,
        deadline_ns: t_ns,
        delivery_ns: t_ns,
    };
    let (status, fix) = match replay.observe(clock, Some(&observed)).map_err(Dynamics)? {
        ReplayObservation::Fresh(o) => ("fresh", Some(o)),
        ReplayObservation::Stale(o) => ("held", Some(o)),
        ReplayObservation::Unavailable => ("none", None),
    };
    let pos_ned = fix.map(|o| o.sample.position_ned);
    Ok(GnssRow {
        t_ns,
        status,
        pos_ned,
        offset_ned,
        truth_pos_ned,
    })
}

/// Flies the scenario until the ground or the duration, whichever comes first.
pub fn record(s: &DemoScenario) -> Result<Recording, DemoError> {
    let body = DragBody::new(s.mass_kg, s.drag_area_m2)?;
    let layers = s.wind_layers();
    let wind = WindProfile::new(&layers).map_err(Wind)?;
    let mut ramps = ramps(s)?;
    let rules = s.outage_rules()?;
    let mut replay = NavigationReplay::new(&rules);
    let (mut state, mut clock) = release(s);
    let mut sensor = gnss_sensor(s, clock)?;
    let mut truth = vec![truth_row(0, &state, &wind)?];
    let mut gnss = Vec::new();
    let mut end_reason = "duration";
    while clock.tick < s.duration_ticks && end_reason == "duration" {
        step_drag_body(&mut state, &mut clock, &body, &wind, s.ground_altitude_m)?;
        if let Some(sample) = sensor.sample(clock, &state, &mut ()).map_err(Dynamics)? {
            gnss.push(gnss_row(clock, sample, &mut ramps, &mut replay)?);
        }
        if -state.pos_ned[2] <= 0.0 {
            end_reason = "ground";
        }
        let last = end_reason == "ground" || clock.tick == s.duration_ticks;
        if last || clock.tick.is_multiple_of(s.record_every_ticks) {
            truth.push(truth_row(clock.time_ns, &state, &wind)?);
        }
    }
    let (format, scenario, dt_ns) = (RECORDING_FORMAT, s.name.clone(), s.time_step_ns);
    let (notes, faults) = (NOTES, fault_spans(s));
    Ok(Recording {
        format,
        scenario,
        dt_ns,
        end_reason,
        notes,
        faults,
        truth,
        gnss,
    })
}
