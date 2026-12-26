//! Records a short synthetic run in memory, replays it and prints a digest.

use sixdof_cli::{
    record_local, replay_local, ControllerAdapter, LocalTranscript, ReplayError, Scenario,
    Simulation,
};
use sixdof_hil_proto::ack::Ack;

const DURATION_NS: u64 = 800_000_000;
const SCENARIO: &str = r#"
seed = 42
start_time = { value = 0, unit = "s" }
time_step = { value = 100, unit = "ms" }
sensors = [{ id = "imu", period = { value = 100, unit = "ms" } }]
"#;

#[derive(Debug, PartialEq, Eq)]
pub struct Outcome {
    pub digest: u64,
    pub final_tick: u64,
}

fn fixture() -> Simulation {
    let scenario = Scenario::from_toml(SCENARIO).expect("valid built-in scenario");
    Simulation::free_fall(&scenario).expect("valid initial state")
}

pub fn record() -> Result<LocalTranscript<u64>, ReplayError> {
    let mut simulation = fixture();
    let mut adapter = ControllerAdapter::new(simulation.clock.tick);
    record_local(
        &mut simulation,
        &mut adapter,
        DURATION_NS,
        |tick| tick * 10,
        |tick| Some(Ack { tick }),
    )
}

/// FNV-1a over the replayed inputs and the final body state.
fn digest(transcript: &LocalTranscript<u64>, simulation: &Simulation) -> u64 {
    let body = simulation.body;
    let inputs = transcript
        .records()
        .iter()
        .flat_map(|record| [record.tick, record.time_ns, record.input, record.ack.tick]);
    let state = [&body.pos_ned[..], &body.vel_b, &body.quat_nb, &body.omega_b];
    inputs
        .chain(state.concat().into_iter().map(f64::to_bits))
        .flat_map(u64::to_le_bytes)
        .fold(0xcbf2_9ce4_8422_2325, |hash, byte| {
            (hash ^ u64::from(byte)).wrapping_mul(0x0100_0000_01b3)
        })
}

pub fn replay(transcript: &LocalTranscript<u64>) -> Result<Outcome, ReplayError> {
    let mut simulation = fixture();
    let mut adapter = ControllerAdapter::new(simulation.clock.tick);
    replay_local(&mut simulation, &mut adapter, DURATION_NS, transcript)?;
    Ok(Outcome {
        digest: digest(transcript, &simulation),
        final_tick: simulation.clock.tick,
    })
}

fn main() -> Result<(), ReplayError> {
    let outcome = replay(&record()?)?;
    println!(
        "digest={:016x} final_tick={}",
        outcome.digest, outcome.final_tick
    );
    Ok(())
}
