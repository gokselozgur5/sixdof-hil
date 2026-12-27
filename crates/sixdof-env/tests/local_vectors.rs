use sixdof_env::{
    ecef_covariance_to_ned, ecef_velocity_to_ned, geodetic_to_ecef, LocalNed, LocalVectorError,
};

fn ned_axes(lat_deg: f64, lon_deg: f64) -> [[f64; 3]; 3] {
    let (sin_lat, cos_lat) = lat_deg.to_radians().sin_cos();
    let (sin_lon, cos_lon) = lon_deg.to_radians().sin_cos();
    [
        [-sin_lat * cos_lon, -sin_lat * sin_lon, cos_lat],
        [-sin_lon, cos_lon, 0.0],
        [-cos_lat * cos_lon, -cos_lat * sin_lon, -sin_lat],
    ]
}

fn rotate(axes: [[f64; 3]; 3], vector: [f64; 3]) -> [f64; 3] {
    axes.map(|axis| axis[0] * vector[0] + axis[1] * vector[1] + axis[2] * vector[2])
}

fn rotate_covariance(axes: [[f64; 3]; 3], covariance: [[f64; 3]; 3]) -> [[f64; 3]; 3] {
    let mut rotated = [[0.0; 3]; 3];
    for (row, axis_i) in axes.into_iter().enumerate() {
        for (column, axis_j) in axes.into_iter().enumerate() {
            let projected = rotate(covariance, axis_j);
            rotated[row][column] =
                axis_i[0] * projected[0] + axis_i[1] * projected[1] + axis_i[2] * projected[2];
        }
    }
    rotated
}

fn assert_vec(actual: [f64; 3], expected: [f64; 3]) {
    for (got, want) in actual.into_iter().zip(expected) {
        assert!((got - want).abs() < 1.0e-12, "{actual:?} != {expected:?}");
    }
}

#[test]
fn velocity_position_and_covariance_share_one_local_origin() {
    let origin = [37.5, -122.3, 40.0];
    let frame = LocalNed::from_geodetic(origin[0], origin[1], origin[2]).unwrap();
    let origin_ecef = geodetic_to_ecef(origin[0], origin[1], origin[2]).unwrap();
    let axes = ned_axes(origin[0], origin[1]);
    let position_ecef = [
        origin_ecef[0] + 12.0,
        origin_ecef[1] - 7.5,
        origin_ecef[2] + 3.25,
    ];
    let velocity_ecef = [4.0, -1.5, 2.25];
    let covariance_ecef = [[4.0, 1.2, 0.3], [1.2, 3.0, -0.4], [0.3, -0.4, 2.0]];
    let delta = [
        position_ecef[0] - origin_ecef[0],
        position_ecef[1] - origin_ecef[1],
        position_ecef[2] - origin_ecef[2],
    ];
    assert_vec(
        frame.ecef_to_ned(position_ecef).unwrap(),
        rotate(axes, delta),
    );
    assert_vec(
        ecef_velocity_to_ned(&frame, velocity_ecef).unwrap(),
        rotate(axes, velocity_ecef),
    );
    let covariance_ned = ecef_covariance_to_ned(&frame, covariance_ecef).unwrap();
    let expected = rotate_covariance(axes, covariance_ecef);
    for row in 0..3 {
        assert_vec(covariance_ned[row], expected[row]);
    }
}

fn length(vector: [f64; 3]) -> f64 {
    (vector[0] * vector[0] + vector[1] * vector[1] + vector[2] * vector[2]).sqrt()
}

fn trace(covariance: [[f64; 3]; 3]) -> f64 {
    covariance[0][0] + covariance[1][1] + covariance[2][2]
}

#[test]
fn length_and_trace_survive_while_positions_include_the_origin() {
    let origin = [37.5, -122.3, 40.0];
    let frame = LocalNed::from_geodetic(origin[0], origin[1], origin[2]).unwrap();
    let origin_ecef = geodetic_to_ecef(origin[0], origin[1], origin[2]).unwrap();
    let velocity_ecef = [4.0, -1.5, 2.25];
    let covariance_ecef = [[4.0, 1.2, 0.3], [1.2, 3.0, -0.4], [0.3, -0.4, 2.0]];
    let position_ned = frame.ecef_to_ned(origin_ecef).unwrap();
    let velocity_ned = ecef_velocity_to_ned(&frame, velocity_ecef).unwrap();
    let covariance_ned = ecef_covariance_to_ned(&frame, covariance_ecef).unwrap();

    assert_vec(position_ned, [0.0, 0.0, 0.0]);
    assert!((length(velocity_ned) - length(velocity_ecef)).abs() < 1.0e-12);
    assert!((trace(covariance_ned) - trace(covariance_ecef)).abs() < 1.0e-12);
    let translated_velocity = frame.ecef_to_ned(velocity_ecef).unwrap();
    assert!((length(translated_velocity) - length(velocity_ecef)).abs() > 1.0);
}

#[test]
fn rejects_nonfinite_velocity_and_covariance_inputs() {
    let frame = LocalNed::from_geodetic(37.5, -122.3, 40.0).unwrap();
    let finite_cov = [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]];
    for value in [f64::NAN, f64::INFINITY, f64::NEG_INFINITY] {
        assert_eq!(
            ecef_velocity_to_ned(&frame, [value, 0.0, 0.0]),
            Err(LocalVectorError::NonFiniteInput)
        );
        let mut covariance = finite_cov;
        covariance[1][2] = value;
        assert_eq!(
            ecef_covariance_to_ned(&frame, covariance),
            Err(LocalVectorError::NonFiniteInput)
        );
    }
}

#[test]
fn rotation_survives_an_origin_far_from_the_earth() {
    let frame = LocalNed::from_geodetic(0.0, 0.0, 1.0e17).unwrap();
    let covariance_ecef = [[1.0, 0.0, 0.0], [0.0, 2.0, 0.0], [0.0, 0.0, 3.0]];

    let velocity_ned = ecef_velocity_to_ned(&frame, [1.0, 0.0, 0.0]).unwrap();
    let covariance_ned = ecef_covariance_to_ned(&frame, covariance_ecef).unwrap();

    assert_vec(velocity_ned, [0.0, 0.0, -1.0]);
    assert_vec(covariance_ned[0], [3.0, 0.0, 0.0]);
    assert_vec(covariance_ned[1], [0.0, 2.0, 0.0]);
    assert_vec(covariance_ned[2], [0.0, 0.0, 1.0]);
}
