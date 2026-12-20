use sixdof_env::{unwrap_longitude_series, LongitudeError};

fn increments(series: &[Option<f64>]) -> Vec<f64> {
    series
        .windows(2)
        .map(|pair| pair[1].unwrap() - pair[0].unwrap())
        .collect()
}

#[test]
fn eastward_and_westward_crossings_keep_successive_increments() {
    let eastward = [Some(179.0), Some(179.5), Some(-179.5), Some(-179.0)];
    let mut unwrapped_east = [None; 4];
    unwrap_longitude_series(&eastward, &mut unwrapped_east).unwrap();
    assert_eq!(
        unwrapped_east,
        [Some(179.0), Some(179.5), Some(180.5), Some(181.0)]
    );
    assert_eq!(increments(&unwrapped_east), [0.5, 1.0, 0.5]);

    let westward = [Some(-179.0), Some(-179.5), Some(179.5), Some(179.0)];
    let mut unwrapped_west = [None; 4];
    unwrap_longitude_series(&westward, &mut unwrapped_west).unwrap();
    assert_eq!(
        unwrapped_west,
        [Some(-179.0), Some(-179.5), Some(-180.5), Some(-181.0)]
    );
    assert_eq!(increments(&unwrapped_west), [-0.5, -1.0, -0.5]);
}

#[test]
fn gap_resets_continuity_and_half_turn_chooses_east() {
    let records = [Some(179.0), Some(-179.0), None, Some(-179.0), Some(-178.5)];
    let mut unwrapped = [None; 5];
    unwrap_longitude_series(&records, &mut unwrapped).unwrap();
    assert_eq!(
        unwrapped,
        [Some(179.0), Some(181.0), None, Some(-179.0), Some(-178.5)]
    );

    let half_turn = [Some(0.0), Some(-180.0), Some(0.0)];
    let mut unwrapped_half = [None; 3];
    unwrap_longitude_series(&half_turn, &mut unwrapped_half).unwrap();
    assert_eq!(unwrapped_half, [Some(0.0), Some(180.0), Some(360.0)]);
    assert_eq!(increments(&unwrapped_half), [180.0, 180.0]);
}

#[test]
fn rejects_nonfinite_samples_and_length_mismatch() {
    let mut short = [None; 1];
    assert_eq!(
        unwrap_longitude_series(&[Some(0.0), Some(1.0)], &mut short),
        Err(LongitudeError::LengthMismatch)
    );
    for value in [f64::NAN, f64::INFINITY, f64::NEG_INFINITY] {
        let mut out = [None; 1];
        assert_eq!(
            unwrap_longitude_series(&[Some(value)], &mut out),
            Err(LongitudeError::NonFiniteInput)
        );
    }
}
