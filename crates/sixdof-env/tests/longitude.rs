use sixdof_env::unwrap_longitude_series;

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
