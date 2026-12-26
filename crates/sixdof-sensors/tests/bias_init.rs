use sixdof_sensors::{IdealImuSample, ImuBiasWalk};

const GYRO_STD: [f64; 3] = [0.01, 0.02, 0.03];
const ACCEL_STD: [f64; 3] = [0.1, 0.2, 0.3];

fn axes(sample: IdealImuSample) -> [f64; 6] {
    let [gx, gy, gz] = sample.angular_rate_b;
    let [ax, ay, az] = sample.specific_force_b;
    [gx, gy, gz, ax, ay, az]
}

fn draw(walk: &mut ImuBiasWalk) -> [[f64; 6]; 3] {
    std::array::from_fn(|_| axes(walk.sample(10_000_000).unwrap()))
}

fn initialized(density: f64, scale: f64) -> ImuBiasWalk {
    ImuBiasWalk::new(7, [density; 3], [density; 3])
        .unwrap()
        .with_initial_bias(GYRO_STD.map(|s| s * scale), ACCEL_STD.map(|s| s * scale))
        .unwrap()
}

#[test]
fn initial_offset_scales_without_shifting_the_walk() {
    let plain = draw(&mut ImuBiasWalk::new(7, [0.5; 3], [0.5; 3]).unwrap());
    let offsets = [1.0, 2.0].map(|scale| draw(&mut initialized(0.0, scale))[0]);
    let walks = [1.0, 2.0].map(|scale| draw(&mut initialized(0.5, scale)));
    for axis in 0..6 {
        assert!(offsets[0][axis] != 0.0);
        assert!((offsets[1][axis] - 2.0 * offsets[0][axis]).abs() < 1e-12);
        for (walk, offset) in walks.iter().zip(offsets) {
            for n in 0..3 {
                assert!((walk[n][axis] - offset[axis] - plain[n][axis]).abs() < 1e-12);
            }
        }
    }
}
