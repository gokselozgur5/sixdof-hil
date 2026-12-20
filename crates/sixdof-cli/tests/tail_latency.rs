#![forbid(unsafe_code)]

use sixdof_dynamics::{MassProperties, RigidBody6Dof, SimClock, SimError, Wrench};

const DT_NS: u64 = 1_000_000;
const GRAVITY_NED: [f64; 3] = [0.0, 0.0, 9.81];

struct Plant {
    body: RigidBody6Dof,
    clock: SimClock,
    mass: MassProperties,
}

impl Plant {
    fn new() -> Self {
        Self {
            body: RigidBody6Dof {
                pos_ned: [0.0, 0.0, -1000.0],
                vel_b: [0.0; 3],
                quat_nb: [1.0, 0.0, 0.0, 0.0],
                omega_b: [0.0; 3],
            },
            clock: SimClock {
                tick: 0,
                time_ns: 0,
                dt_ns: DT_NS,
            },
            mass: MassProperties::new(1.0, [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]])
                .expect("valid unit mass and inertia"),
        }
    }

    fn step(&mut self, force_b: [f64; 3]) -> Result<(), SimError> {
        let wrench = Wrench {
            force_b,
            torque_b: [0.0; 3],
        };
        self.body
            .step(&mut self.clock, &self.mass, wrench, GRAVITY_NED)
    }
}

#[test]
fn synthetic_plant_advances_one_kilohertz_step() {
    let mut plant = Plant::new();
    plant.step([0.0; 3]).expect("initial plant step");
    assert_eq!(plant.clock.dt_ns, DT_NS);
    assert_eq!(plant.clock.tick, 1);
    assert!(plant.body.pos_ned[2] > -1000.0);
}
