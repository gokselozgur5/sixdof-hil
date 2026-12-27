use std::{
    fmt,
    fs::{self, OpenOptions},
    io::{self, Write},
    marker::PhantomData,
    path::Path,
    sync::atomic::{AtomicU64, Ordering},
};

use serde::{
    de::{value::MapAccessDeserializer, MapAccess, Visitor},
    Deserialize, Deserializer, Serialize,
};

use crate::{
    replay_case, CaseManifest, CaseReport, CaseState, Scenario, CHECKPOINT_MODEL_REVISION,
};

#[derive(Deserialize, Serialize)]
struct BatchIdentity {
    model_revision: u32,
    scenario: Vec<u8>,
    #[serde(deserialize_with = "named_cases")]
    cases: Vec<CaseManifest>,
}

#[derive(Deserialize, Serialize)]
struct CaseRecord {
    // Absent in older records, which are rejected rather than assumed current.
    model_revision: Option<u32>,
    scenario: Vec<u8>,
    // Keep the original JSON bytes for the CLI report stream.
    report: String,
}

#[derive(Deserialize)]
#[serde(bound(deserialize = "T: Deserialize<'de>"))]
struct Named<T>(#[serde(deserialize_with = "named")] T);

fn named<'de, D, T>(deserializer: D) -> Result<T, D::Error>
where
    D: Deserializer<'de>,
    T: Deserialize<'de>,
{
    struct NamedFields<T>(PhantomData<T>);

    impl<'de, T: Deserialize<'de>> Visitor<'de> for NamedFields<T> {
        type Value = T;

        fn expecting(&self, formatter: &mut fmt::Formatter<'_>) -> fmt::Result {
            formatter.write_str("a JSON object with named fields")
        }

        fn visit_map<M: MapAccess<'de>>(self, map: M) -> Result<T, M::Error> {
            T::deserialize(MapAccessDeserializer::new(map))
        }
    }

    deserializer.deserialize_map(NamedFields(PhantomData))
}

fn named_cases<'de, D: Deserializer<'de>>(deserializer: D) -> Result<Vec<CaseManifest>, D::Error> {
    let cases = Vec::<Named<CaseManifest>>::deserialize(deserializer)?;
    Ok(cases.into_iter().map(|Named(case)| case).collect())
}

#[derive(Deserialize)]
struct RecordedCase {
    #[serde(deserialize_with = "named")]
    manifest: CaseManifest,
    #[serde(rename = "outcome")]
    _outcome: RecordedOutcome,
}

#[derive(Deserialize)]
enum RecordedOutcome {
    Ok(#[allow(dead_code)] RecordedState),
    Err(#[allow(dead_code)] RecordedError),
}

#[derive(Deserialize)]
struct RecordedState {
    #[serde(flatten, with = "CaseStateWire")]
    _state: CaseState,
}

#[derive(Deserialize)]
#[serde(remote = "CaseState")]
struct CaseStateWire {
    tick: u64,
    time_ns: u64,
    position_ned: [f64; 3],
    velocity_body: [f64; 3],
}

#[derive(Deserialize)]
struct RecordedError {
    #[serde(rename = "last_completed_tick")]
    _last_completed_tick: u64,
    #[serde(flatten)]
    _failure: RecordedFailure,
}

#[derive(Deserialize)]
#[serde(tag = "kind", rename_all = "snake_case")]
enum RecordedFailure {
    UnalignedDuration,
    ClockOverflow,
    MissingAck,
    UnexpectedAck {
        #[serde(rename = "received")]
        _received: u64,
    },
    Dynamics {
        #[serde(rename = "detail")]
        _detail: String,
    },
}

/// Writes a batch report in index order, retaining completed reports in a
/// dedicated checkpoint directory. Reusing that directory requires the same
/// model revision and identical canonical scenario and case inputs. Failed case outcomes are also retained.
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
        model_revision: CHECKPOINT_MODEL_REVISION,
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
    let Named(recorded): Named<BatchIdentity> = serde_json::from_slice(&fs::read(header)?)?;
    if recorded.model_revision != identity.model_revision {
        return Err(invalid("checkpoint model revision differs"));
    }
    if recorded.scenario != identity.scenario {
        return Err(invalid("checkpoint scenario differs"));
    }
    if recorded.cases != identity.cases {
        return Err(invalid("checkpoint case list differs"));
    }

    let mut missing = Vec::new();
    for &manifest in &identity.cases {
        let path = directory.join(format!("case-{}.json", manifest.index));
        match fs::read(&path) {
            Ok(bytes) => {
                validate_case(&bytes, &identity.scenario, manifest)?;
            }
            Err(error) if error.kind() == io::ErrorKind::NotFound => missing.push(manifest),
            Err(error) => return Err(error),
        }
    }
    for manifest in missing {
        let path = directory.join(format!("case-{}.json", manifest.index));
        if !path.try_exists()? {
            let report = CaseReport {
                manifest,
                outcome: replay_case(scenario, manifest),
            };
            publish(
                &path,
                &CaseRecord {
                    model_revision: Some(identity.model_revision),
                    scenario: identity.scenario.clone(),
                    report: serde_json::to_string(&report)?,
                },
            )?;
        }
    }

    output.write_all(b"[")?;
    for manifest in identity.cases {
        let bytes = fs::read(directory.join(format!("case-{}.json", manifest.index)))?;
        let record = validate_case(&bytes, &identity.scenario, manifest)?;
        if manifest.index != 0 {
            output.write_all(b",")?;
        }
        output.write_all(record.report.as_bytes())?;
    }
    output.write_all(b"]\n")
}

fn validate_case(bytes: &[u8], scenario: &[u8], manifest: CaseManifest) -> io::Result<CaseRecord> {
    let Named(record): Named<CaseRecord> = serde_json::from_slice(bytes)?;
    if record.model_revision != Some(CHECKPOINT_MODEL_REVISION) {
        return Err(invalid(format!(
            "checkpoint case {} model revision differs",
            manifest.index
        )));
    }
    if record.scenario != scenario {
        return Err(invalid(format!(
            "checkpoint case {} scenario differs",
            manifest.index
        )));
    }
    let Named(report): Named<RecordedCase> = serde_json::from_str(&record.report)?;
    if report.manifest != manifest {
        return Err(invalid(format!(
            "checkpoint case {} manifest differs",
            manifest.index
        )));
    }
    Ok(record)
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
