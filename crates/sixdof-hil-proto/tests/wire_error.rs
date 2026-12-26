use std::error::Error;

use sixdof_dynamics::SimError;
use sixdof_hil_proto::wire::WireError;

#[test]
fn simulation_forwards_display_and_source() {
    let inner = SimError::Crc32cMismatch;
    let error = WireError::Simulation(inner);

    assert_eq!(error.to_string(), format!("invalid wire frame: {inner}"));
    assert!(!error.to_string().ends_with(&format!("{inner:?}")));
    assert_eq!(
        error.source().and_then(|e| e.downcast_ref::<SimError>()),
        Some(&inner)
    );
}

#[test]
fn protocol_variants_have_no_source() {
    for (error, message) in [
        (
            WireError::UnsupportedVersion(2),
            "unsupported wire version 2",
        ),
        (WireError::UnknownKind(9), "unknown frame kind 9"),
    ] {
        assert!(error.source().is_none());
        assert_eq!(error.to_string(), message);
    }
}
