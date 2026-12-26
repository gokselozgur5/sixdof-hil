use std::error::Error;

use sixdof_cli::CheckpointError;
use sixdof_dynamics::SimError;

fn assert_distinct(messages: &[String]) {
    for (index, message) in messages.iter().enumerate() {
        assert!(!message.is_empty());
        assert!(!messages[..index].contains(message), "repeated: {message}");
    }
}

fn assert_sim_source(error: &dyn Error) {
    let source = error.source().and_then(|source| source.downcast_ref());
    assert_eq!(source, Some(&SimError::NonFiniteState));
}

#[test]
fn checkpoint_errors_have_distinct_messages_and_a_source() {
    let revision = |expected, found| CheckpointError::IncompatibleModelRevision { expected, found };
    let dynamics = CheckpointError::Dynamics(SimError::NonFiniteState);
    assert_distinct(&[
        CheckpointError::NotAtSensorBoundary.to_string(),
        revision(1, 2).to_string(),
        revision(2, 1).to_string(),
        dynamics.to_string(),
    ]);
    let message = revision(1, 2).to_string();
    assert!(message.contains('1') && message.contains('2'));
    assert_sim_source(&dynamics);
}
