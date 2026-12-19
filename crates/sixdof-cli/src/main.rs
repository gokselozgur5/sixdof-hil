#![forbid(unsafe_code)]

use std::{env, error::Error, fs, io::Write, path::Path, process::ExitCode};

use sixdof_cli::{run, run_batch, CaseManifest, RunError, RunFailure, Scenario, Simulation};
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
    if path == "batch" {
        const BATCH_USAGE: &str = "usage: sixdof-cli batch <scenario> <duration-ns> <case-count>";
        let scenario_path = args.next().ok_or(BATCH_USAGE)?;
        let duration = args.next().ok_or(BATCH_USAGE)?;
        let count = args.next().ok_or(BATCH_USAGE)?;
        if args.next().is_some() {
            return Err(BATCH_USAGE.into());
        }
        let duration_ns = duration.to_str().ok_or(BATCH_USAGE)?.parse::<u64>()?;
        let count = count.to_str().ok_or(BATCH_USAGE)?.parse::<u64>()?;
        let scenario = load_scenario(Path::new(&scenario_path))?;
        let cases = (0..count).map(|index| CaseManifest::new(scenario.seed, index, duration_ns));
        return write_json(&run_batch(&scenario, cases));
    }
    if path == "replay" {
        const REPLAY_USAGE: &str = "usage: sixdof-cli replay <scenario> <manifest.json>";
        let scenario_path = args.next().ok_or(REPLAY_USAGE)?;
        let manifest_path = args.next().ok_or(REPLAY_USAGE)?;
        if args.next().is_some() {
            return Err(REPLAY_USAGE.into());
        }
        let scenario = load_scenario(Path::new(&scenario_path))?;
        let manifest = serde_json::from_slice(&fs::read(manifest_path)?)?;
        return write_json(&run_batch(&scenario, [manifest]));
    }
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

fn write_json(value: &impl serde::Serialize) -> Result<(), Box<dyn Error>> {
    let mut output = std::io::stdout().lock();
    serde_json::to_writer(&mut output, value)?;
    writeln!(output)?;
    Ok(())
}
