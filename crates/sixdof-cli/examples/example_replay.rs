//! Records a short synthetic run in memory.

use sixdof_cli::{
    record_local, ControllerAdapter, LocalTranscript, ReplayError, Scenario, Simulation,
};
use sixdof_hil_proto::ack::Ack;

const DURATION_NS: u64 = 800_000_000;
const SCENARIO: &str = r#"
seed = 42
start_time = { value = 0, unit = "s" }
time_step = { value = 100, unit = "ms" }
sensors = [{ id = "imu", period = { value = 100, unit = "ms" } }]
"#;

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

fn main() -> Result<(), ReplayError> {
    println!("records={}", record()?.records().len());
    Ok(())
}
