#![forbid(unsafe_code)]

use std::{fs, path::Path};

#[test]
fn every_library_forbids_unsafe_code() {
    let crates = Path::new(env!("CARGO_MANIFEST_DIR")).parent().unwrap();
    let mut libraries = 0;
    for entry in fs::read_dir(crates).unwrap() {
        let library = entry.unwrap().path().join("src/lib.rs");
        if !library.is_file() {
            continue;
        }
        let source = fs::read_to_string(&library).unwrap();
        assert!(
            source.lines().any(|line| line == "#![forbid(unsafe_code)]"),
            "{} lacks the unsafe-code ban",
            library.display()
        );
        libraries += 1;
    }
    assert!(libraries >= 8, "found only {libraries} libraries");
}
