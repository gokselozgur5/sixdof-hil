use std::{
    fs::{self, OpenOptions},
    io::{self, Write},
    path::Path,
    sync::atomic::{AtomicU64, Ordering},
};

use serde::{Deserialize, Serialize};

use crate::{run_batch, CaseManifest, Scenario};

#[derive(Deserialize, Serialize)]
struct BatchIdentity {
    scenario: Vec<u8>,
    cases: Vec<CaseManifest>,
}

/// Writes a batch report in index order, retaining completed reports in a
/// dedicated checkpoint directory. Reusing that directory requires identical
/// canonical scenario and case inputs. Failed case outcomes are also retained.
pub fn write_resumable_batch(
    scenario: &Scenario,
    duration_ns: u64,
    count: usize,
    directory: &Path,
    mut output: impl Write,
) -> io::Result<()> {
    let mut cases = Vec::new();
    cases.try_reserve_exact(count).map_err(io::Error::other)?;
    cases.extend(
        (0..count).map(|index| CaseManifest::new(scenario.seed, index as u64, duration_ns)),
    );
    let identity = BatchIdentity {
        scenario: scenario.canonical_identity(),
        cases,
    };
    fs::create_dir_all(directory)?;
    let header = directory.join("batch.json");
    if !header.try_exists()? {
        for entry in fs::read_dir(directory)? {
            if entry?.file_name().to_string_lossy().starts_with("case-") && !header.try_exists()? {
                return Err(invalid("checkpoint has case records but no batch metadata"));
            }
        }
        publish(&header, &identity)?;
    }
    let recorded: BatchIdentity = serde_json::from_slice(&fs::read(header)?)?;
    if recorded.scenario != identity.scenario {
        return Err(invalid("checkpoint scenario differs"));
    }
    if recorded.cases != identity.cases {
        return Err(invalid("checkpoint case list differs"));
    }

    let reports = run_batch(scenario, identity.cases);
    serde_json::to_writer(&mut output, &reports)?;
    output.write_all(b"\n")
}

fn invalid(message: impl Into<String>) -> io::Error {
    io::Error::new(io::ErrorKind::InvalidData, message.into())
}

// Publish a closed, complete file without replacing a record another process
// may already have published. Unpublished files left by interruption are ignored.
fn publish(path: &Path, value: &impl Serialize) -> io::Result<()> {
    static NEXT_FILE: AtomicU64 = AtomicU64::new(0);
    let (temporary, mut file) = loop {
        let sequence = NEXT_FILE.fetch_add(1, Ordering::Relaxed);
        let temporary = path.with_file_name(format!(".pending-{}-{sequence}", std::process::id()));
        match OpenOptions::new()
            .write(true)
            .create_new(true)
            .open(&temporary)
        {
            Ok(file) => break (temporary, file),
            Err(error) if error.kind() == io::ErrorKind::AlreadyExists => continue,
            Err(error) => return Err(error),
        }
    };
    let result = (|| {
        serde_json::to_writer(&mut file, value)?;
        file.sync_all()?;
        drop(file);
        match fs::hard_link(&temporary, path) {
            Err(error) if error.kind() == io::ErrorKind::AlreadyExists => Ok(()),
            result => result,
        }
    })();
    let cleanup = fs::remove_file(temporary);
    result.and(cleanup)
}
