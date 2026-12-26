use std::error::Error;

use sixdof_cli::{CompareError, SummarizeError, TrialSide};

fn assert_messages<E: Error + Copy + 'static>(errors: &[E]) {
    let mut seen = Vec::new();
    for &error in errors {
        let message = Box::<dyn Error>::from(error).to_string();
        assert!(!message.is_empty());
        assert_ne!(message, format!("{error:?}"));
        assert!(!seen.contains(&message), "repeated message: {message}");
        seen.push(message);
    }
}

#[test]
fn summarize_errors_name_variant_and_index() {
    let errors = [
        SummarizeError::DuplicateIndex { index: 3 },
        SummarizeError::Overlap { index: 3 },
        SummarizeError::NonFiniteMetric { index: 3 },
        SummarizeError::DuplicateIndex { index: 4 },
    ];
    assert_messages(&errors);
    for error in &errors[..3] {
        assert!(error.to_string().contains('3'));
    }
}

#[test]
fn compare_errors_name_side_and_index() {
    let at = |index, side| CompareError::DuplicateIndex { index, side };
    let errors = [
        at(3, TrialSide::Baseline),
        at(3, TrialSide::Candidate),
        at(4, TrialSide::Baseline),
    ];
    assert_messages(&errors);
    assert!(errors[0].to_string().contains('3'));
}
