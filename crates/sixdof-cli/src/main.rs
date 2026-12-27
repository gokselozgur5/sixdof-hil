#![forbid(unsafe_code)]

use std::{alloc::Layout, env, error::Error, fs, io, io::Write, path::Path, process::ExitCode};

use serde::{ser::SerializeSeq, Serializer};
use sixdof_cli::{
    run, run_batch, write_resumable_batch, CaseManifest, CaseReport, RunError, RunFailure,
    Scenario, Simulation,
};
use sixdof_hil_proto::ack::Ack;

#[derive(serde::Deserialize)]
#[serde(deny_unknown_fields)]
struct ManifestInput {
    index: u64,
    seed: u64,
    duration_ns: u64,
}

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
        const BATCH_USAGE: &str = "usage: sixdof-cli batch <scenario> <duration-ns> <case-count> [--checkpoint <directory>]";
        let scenario_path = args.next().ok_or(BATCH_USAGE)?;
        let duration = args.next().ok_or(BATCH_USAGE)?;
        let count = args.next().ok_or(BATCH_USAGE)?;
        let checkpoint = match args.next() {
            None => None,
            Some(flag) if flag == "--checkpoint" => Some(args.next().ok_or(BATCH_USAGE)?),
            Some(_) => return Err(BATCH_USAGE.into()),
        };
        if args.next().is_some() {
            return Err(BATCH_USAGE.into());
        }
        let duration_ns = duration.to_str().ok_or(BATCH_USAGE)?.parse::<u64>()?;
        let count = count.to_str().ok_or(BATCH_USAGE)?.parse::<u64>()?;
        let scenario = load_scenario(Path::new(&scenario_path))?;
        let count = batch_count(count)?;
        if let Some(directory) = checkpoint {
            return Ok(write_resumable_batch(
                &scenario,
                duration_ns,
                count,
                Path::new(&directory),
                io::stdout().lock(),
            )?);
        }
        return write_batch(&scenario, duration_ns, count);
    }
    if path == "replay" {
        const REPLAY_USAGE: &str = "usage: sixdof-cli replay <scenario> <manifest.json>";
        let scenario_path = args.next().ok_or(REPLAY_USAGE)?;
        let manifest_path = args.next().ok_or(REPLAY_USAGE)?;
        if args.next().is_some() {
            return Err(REPLAY_USAGE.into());
        }
        let scenario = load_scenario(Path::new(&scenario_path))?;
        let bytes = fs::read(manifest_path)?;
        if !bytes.trim_ascii_start().starts_with(b"{") {
            return Err("replay manifest must be a JSON object with named fields".into());
        }
        let input: ManifestInput = serde_json::from_slice(&bytes)?;
        let manifest = CaseManifest {
            index: input.index,
            seed: input.seed,
            duration_ns: input.duration_ns,
        };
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

fn batch_count(count: u64) -> io::Result<usize> {
    let oversized = || {
        io::Error::new(
            io::ErrorKind::InvalidInput,
            format!("batch case count {count} exceeds the supported report capacity"),
        )
    };
    let count = usize::try_from(count).map_err(|_| oversized())?;
    Layout::array::<CaseReport>(count).map_err(|_| oversized())?;
    Ok(count)
}

fn write_batch(scenario: &Scenario, duration_ns: u64, count: usize) -> Result<(), Box<dyn Error>> {
    const CHUNK_SIZE: usize = 256;
    let mut output = io::stdout().lock();
    let mut serializer = serde_json::Serializer::new(&mut output);
    let mut sequence = serializer.serialize_seq(Some(count))?;
    for start in (0..count).step_by(CHUNK_SIZE) {
        let end = start.saturating_add(CHUNK_SIZE).min(count);
        let cases =
            (start..end).map(|index| CaseManifest::new(scenario.seed, index as u64, duration_ns));
        for report in run_batch(scenario, cases) {
            sequence.serialize_element(&report)?;
        }
    }
    sequence.end()?;
    writeln!(output)?;
    Ok(())
}

fn write_json(value: &impl serde::Serialize) -> Result<(), Box<dyn Error>> {
    let mut output = std::io::stdout().lock();
    serde_json::to_writer(&mut output, value)?;
    writeln!(output)?;
    Ok(())
}
