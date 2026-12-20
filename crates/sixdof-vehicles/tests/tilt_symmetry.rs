use sixdof_env::AppliedLoad;
use sixdof_vehicles::tilted_load;

const RIGHT_OFFSET_B: [f64; 3] = [2.0, 3.0, 5.0];
const LEFT_OFFSET_B: [f64; 3] = [2.0, -3.0, 5.0];
const THRUST_N: f64 = 12.0;

fn reflect_center_plane(load: AppliedLoad) -> AppliedLoad {
    AppliedLoad {
        offset_b: [load.offset_b[0], -load.offset_b[1], load.offset_b[2]],
        force_b: [load.force_b[0], -load.force_b[1], load.force_b[2]],
        torque_b: [-load.torque_b[0], load.torque_b[1], -load.torque_b[2]],
    }
}

#[test]
fn hover_pair_is_the_center_plane_reflection() {
    let right = tilted_load(RIGHT_OFFSET_B, THRUST_N, 0.0).unwrap();
    let left = tilted_load(LEFT_OFFSET_B, THRUST_N, 0.0).unwrap();
    assert_eq!(
        right,
        AppliedLoad {
            offset_b: RIGHT_OFFSET_B,
            force_b: [0.0, 0.0, -THRUST_N],
            torque_b: [0.0; 3],
        }
    );
    assert_eq!(left, reflect_center_plane(right));
    assert_eq!(left.force_b, [0.0, 0.0, -THRUST_N]);
}
