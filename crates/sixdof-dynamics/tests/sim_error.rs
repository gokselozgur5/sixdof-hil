use sixdof_dynamics::SimError;

// The match is exhaustive, so a new variant has to be added to this chain.
fn next(error: SimError) -> Option<SimError> {
    match error {
        SimError::InvalidStepSize => Some(SimError::NonPositiveMassOrInertia),
        SimError::NonPositiveMassOrInertia => Some(SimError::NonFiniteState),
        SimError::NonFiniteState => Some(SimError::QuaternionDegenerate),
        SimError::QuaternionDegenerate => Some(SimError::BufferTooSmall),
        SimError::BufferTooSmall => Some(SimError::MalformedCobsFrame),
        SimError::MalformedCobsFrame => Some(SimError::Crc32cMismatch),
        SimError::Crc32cMismatch => Some(SimError::OutOfOrderTick),
        SimError::OutOfOrderTick => None,
    }
}

#[test]
fn every_variant_has_its_own_message() {
    let mut seen = Vec::new();
    for error in std::iter::successors(Some(SimError::InvalidStepSize), |&e| next(e)) {
        let message = error.to_string();
        assert!(!message.is_empty(), "{error:?} has an empty message");
        assert_ne!(message, format!("{error:?}"), "message repeats Debug");
        assert!(!seen.contains(&message), "{error:?} reuses a message");
        seen.push(message);
    }
}

#[test]
fn boxes_as_a_standard_error() {
    let boxed: Box<dyn std::error::Error> = Box::from(SimError::Crc32cMismatch);
    assert_eq!(boxed.to_string(), SimError::Crc32cMismatch.to_string());
}
