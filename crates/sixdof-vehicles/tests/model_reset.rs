use sixdof_dynamics::{RigidBody6Dof, SimClock, SimError, Wrench};
use sixdof_env::ActuatorLag;
use sixdof_vehicles::{GearAirframe, GearContact, VehicleAirframe};

/// Landing gear plus one lagged thrust actuator, which holds state between steps.
struct Rig {
    gear: GearAirframe,
    thrust: ActuatorLag,
}

impl VehicleAirframe for Rig {
    type Command = f64;

    fn compute_wrench(
        &mut self,
        c: SimClock,
        s: &RigidBody6Dof,
        cmd: f64,
    ) -> Result<Wrench, SimError> {
        let lag = self.thrust.step(cmd, c.dt_ns);
        let thrust = lag.map_err(|_| SimError::NonFiniteState)?;
        let mut wrench = self.gear.compute_wrench(c, s, ())?;
        wrench.force_b[2] -= thrust;
        Ok(wrench)
    }
}

fn rig(offset_b: [f64; 3], stiffness: f64, time_constant_s: f64) -> Rig {
    let contact = GearContact::new(offset_b, 0.0, stiffness, 5.0).expect("valid contact");
    let thrust = ActuatorLag::new(0.0, [0.0, 100.0], 1000.0, time_constant_s);
    Rig {
        gear: GearAirframe::new(vec![contact]),
        thrust: thrust.expect("valid lag"),
    }
}

fn start() -> (RigidBody6Dof, SimClock) {
    let body = RigidBody6Dof {
        pos_ned: [0.0, 0.0, 0.05],
        vel_b: [0.0; 3],
        quat_nb: [1.0, 0.0, 0.0, 0.0],
        omega_b: [0.0; 3],
    };
    let clock = SimClock {
        tick: 0,
        time_ns: 0,
        dt_ns: 1_000_000,
    };
    (body, clock)
}

#[test]
fn lag_state_carries_between_calls() {
    let mut model = rig([1.0, 0.0, 0.0], 100.0, 0.05);
    let (body, clock) = start();
    let first = model.compute_wrench(clock, &body, 20.0);
    assert_ne!(first, model.compute_wrench(clock, &body, 20.0));
}
