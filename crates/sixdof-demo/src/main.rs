//! `sixdof-demo <scenario.toml> [output-directory]`
#![forbid(unsafe_code)]

use sixdof_demo::{export, record, scenario};
use std::{env, error::Error, fs, path::PathBuf};

fn run() -> Result<(), Box<dyn Error>> {
    let mut args = env::args_os().skip(1);
    let (Some(input), dir, None) = (args.next(), args.next(), args.next()) else {
        return Err("usage: sixdof-demo <scenario.toml> [output-directory]".into());
    };
    let dir = dir.map_or_else(|| PathBuf::from("target/demo"), PathBuf::from);
    let scenario = scenario::from_toml(&fs::read_to_string(input)?)?;
    let recording = record::record(&scenario)?;
    let json = serde_json::to_string(&recording)?;
    let (page, csv) = (export::render_html(&json), export::gnss_csv(&recording));
    fs::create_dir_all(&dir)?;
    for (extension, text) in [("html", page), ("json", json), ("gnss.csv", csv)] {
        let path = dir.join(format!("{}.{extension}", recording.scenario));
        fs::write(&path, text)?;
        println!("{}", path.display());
    }
    Ok(())
}

fn main() {
    if let Err(error) = run() {
        eprintln!("error: {error}");
        std::process::exit(1);
    }
}
