use sixdof_dynamics::{MassProperties, RigidBody6Dof, SimClock, SimError, Wrench};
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

fn variant_a() -> Rig {
    rig([1.0, 0.0, 0.0], 100.0, 0.05)
}

fn variant_b() -> Rig {
    rig([0.0, 1.0, 0.0], 200.0, 0.2)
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

/// Appends the clock and body state after each of 50 steps to `trace`.
fn run(
    model: &mut Rig,
    body: &mut RigidBody6Dof,
    clock: &mut SimClock,
    trace: &mut Vec<(SimClock, RigidBody6Dof)>,
) {
    let inertia = [[0.1, 0.0, 0.0], [0.0, 0.1, 0.0], [0.0, 0.0, 0.1]];
    let mass = MassProperties::new(2.0, inertia).expect("valid mass");
    for _ in 0..50 {
        let wrench = model
            .compute_wrench(*clock, body, 20.0)
            .expect("finite wrench");
        let gravity = [0.0, 0.0, 9.80665];
        body.step(clock, &mass, wrench, gravity)
            .expect("finite step");
        trace.push((*clock, *body));
    }
}

fn fresh(mut model: Rig) -> Vec<(SimClock, RigidBody6Dof)> {
    let (mut body, mut clock) = start();
    let mut trace = Vec::new();
    run(&mut model, &mut body, &mut clock, &mut trace);
    trace
}

#[test]
fn lag_state_carries_between_calls() {
    let mut model = rig([1.0, 0.0, 0.0], 100.0, 0.05);
    let (body, clock) = start();
    let first = model.compute_wrench(clock, &body, 20.0);
    assert_ne!(first, model.compute_wrench(clock, &body, 20.0));
}

#[test]
fn variants_give_different_traces() {
    assert_ne!(fresh(variant_a()), fresh(variant_b()));
}

#[test]
fn reused_storage_matches_a_fresh_run() {
    let (first_a, first_b) = (fresh(variant_a()), fresh(variant_b()));
    let (mut body, mut clock);
    let mut trace = Vec::new();
    for (mut model, expected) in [
        (variant_a(), &first_a),
        (variant_b(), &first_b),
        (variant_a(), &first_a),
    ] {
        (body, clock) = start();
        trace.clear();
        run(&mut model, &mut body, &mut clock, &mut trace);
        assert_eq!(&trace, expected);
    }
}

/// Control: a model that is not rebuilt keeps its lag position and is detected.
#[test]
fn reused_model_gives_a_different_trace() {
    let mut model = variant_a();
    let [first, second] = [(); 2].map(|()| {
        let (mut body, mut clock) = start();
        let mut trace = Vec::new();
        run(&mut model, &mut body, &mut clock, &mut trace);
        trace
    });
    assert_eq!(first, fresh(variant_a()));
    assert_ne!(first, second);
}
