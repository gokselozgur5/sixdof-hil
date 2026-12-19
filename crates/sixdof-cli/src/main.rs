#![forbid(unsafe_code)]

use std::{env, error::Error, fs, io::Write, path::Path, process::ExitCode};

use sixdof_cli::{run, RunError, RunFailure, Scenario, Simulation};
use sixdof_hil_proto::ack::Ack;

fn main() -> ExitCode {
    match execute() {
        Ok(()) => ExitCode::SUCCESS,
        Err(err) => {
            let _ = writeln!(std::io::stderr().lock(), "{err}");
            ExitCode::FAILURE
        }
    }
}

fn execute() -> Result<(), Box<dyn Error>> {
    const USAGE: &str = "usage: sixdof-cli <scenario.toml|scenario.json> <duration-ns>";
    let mut args = env::args_os().skip(1);
    let path = args.next().ok_or(USAGE)?;
    let duration = args.next().ok_or(USAGE)?;
    if args.next().is_some() {
        return Err(USAGE.into());
    }
    let duration_ns = duration.to_str().ok_or(USAGE)?.parse::<u64>()?;
    let scenario = load_scenario(Path::new(&path))?;
    let mut simulation = Simulation::free_fall(&scenario).map_err(|error| RunError {
        last_completed_tick: scenario.clock.tick,
        failure: RunFailure::Dynamics(error),
    })?;
    run(&mut simulation, duration_ns, |tick| Some(Ack { tick }))?;
    let clock = simulation.clock;
    writeln!(
        std::io::stdout().lock(),
        "tick={} time_ns={}",
        clock.tick,
        clock.time_ns
    )?;
    Ok(())
}

fn load_scenario(path: &Path) -> Result<Scenario, Box<dyn Error>> {
    let input = fs::read_to_string(path)?;
    match path.extension().and_then(|ext| ext.to_str()) {
        Some("toml") => Ok(Scenario::from_toml(&input)?),
        Some("json") => Ok(Scenario::from_json(&input)?),
        _ => Err("scenario file extension must be .toml or .json".into()),
    }
}
