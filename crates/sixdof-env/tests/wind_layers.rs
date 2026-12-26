use sixdof_env::{WindLayer, WindProfile, WindProfileError};

fn layer(height_agl_m: f64, north_m_s: f64, east_m_s: f64) -> WindLayer {
    WindLayer {
        height_agl_m,
        north_m_s,
        east_m_s,
    }
}

fn assert_wind(layers: &[WindLayer], height_agl_m: f64, north: f64, east: f64) {
    let profile = WindProfile::new(layers).expect("valid table");
    let wind = profile.sample_ned(height_agl_m).expect("finite height");
    assert!((wind[0] - north).abs() < 1e-9, "north {}", wind[0]);
    assert!((wind[1] - east).abs() < 1e-9, "east {}", wind[1]);
    assert_eq!(wind[2], 0.0, "down");
}

#[test]
fn interpolates_components_not_speed_and_direction() {
    let layers = [layer(0.0, 10.0, 0.0), layer(300.0, 0.0, 10.0)];
    assert_wind(&layers, 100.0, 10.0 - 10.0 / 3.0, 10.0 / 3.0);
}

#[test]
fn uses_the_neighbors_of_irregularly_spaced_layers() {
    let layers = [
        layer(0.0, 2.0, -4.0),
        layer(50.0, 6.0, 1.0),
        layer(300.0, -4.0, 11.0),
        layer(1000.0, 10.0, -3.0),
    ];
    assert_wind(&layers, 20.0, 3.6, -2.0);
    assert_wind(&layers, 50.0, 6.0, 1.0);
    assert_wind(&layers, 100.0, 4.0, 3.0);
    assert_wind(&layers, 650.0, 3.0, 4.0);
}

#[test]
fn holds_the_nearest_layer_outside_the_table() {
    let layers = [layer(10.0, 3.0, -2.0), layer(100.0, 7.0, 5.0)];
    assert_wind(&layers, -5.0, 3.0, -2.0);
    assert_wind(&layers, 10.0, 3.0, -2.0);
    assert_wind(&layers, 100.0, 7.0, 5.0);
    assert_wind(&layers, 5000.0, 7.0, 5.0);
    assert_wind(&layers[..1], 500.0, 3.0, -2.0);
}

#[test]
fn rejects_invalid_tables_and_queries() {
    use WindProfileError::{EmptyTable, NonFiniteInput, NonIncreasingHeights};
    let rejects = |layers: &[WindLayer], error| {
        assert_eq!(WindProfile::new(layers).err(), Some(error), "{layers:?}");
    };
    let low = layer(0.0, 1.0, 2.0);
    rejects(&[], EmptyTable);
    rejects(&[low, layer(0.0, 3.0, 4.0)], NonIncreasingHeights);
    rejects(&[layer(9.0, 3.0, 4.0), low], NonIncreasingHeights);
    let wide = [layer(-f64::MAX, 1.0, 2.0), layer(f64::MAX, 3.0, 4.0)];
    rejects(&wide, NonFiniteInput);
    let profile = WindProfile::new(std::slice::from_ref(&low)).expect("valid table");
    for bad in [f64::NAN, f64::INFINITY, f64::NEG_INFINITY] {
        rejects(&[layer(bad, 1.0, 2.0)], NonFiniteInput);
        rejects(&[layer(0.0, bad, 2.0)], NonFiniteInput);
        rejects(&[low, layer(1.0, 1.0, bad)], NonFiniteInput);
        assert_eq!(profile.sample_ned(bad), Err(NonFiniteInput));
    }
}
