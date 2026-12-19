use sixdof_dynamics::Wrench;
use sixdof_env::{sum_body_wrench, AppliedLoad};
use sixdof_vehicles::tilted_load;
use std::f64::consts::FRAC_PI_2;

const OFFSET_B: [f64; 3] = [2.0, 3.0, 5.0];
const THRUST_N: f64 = 12.0;

#[test]
fn endpoints_match_fixed_vertical_and_horizontal_loads() {
    let fixtures = [
        (0.0, [0.0, 0.0, -12.0], [-36.0, 24.0, 0.0]),
        (FRAC_PI_2, [12.0, 0.0, 0.0], [0.0, 60.0, -36.0]),
    ];

    for (angle, force_b, torque_b) in fixtures {
        let load = tilted_load(OFFSET_B, THRUST_N, angle).unwrap();
        assert_eq!(
            load,
            AppliedLoad {
                offset_b: OFFSET_B,
                force_b,
                torque_b: [0.0; 3],
            }
        );
        assert_eq!(
            sum_body_wrench(&[load]).unwrap(),
            Wrench { force_b, torque_b }
        );
    }
}
