use sixdof_demo::{step_drag_body, DragBody};
use sixdof_dynamics::{RigidBody6Dof, SimClock};
use sixdof_env::{air_density, isa_atmosphere, WindLayer, WindProfile};

fn rho(height_m: f64) -> f64 {
    air_density(isa_atmosphere(height_m).unwrap().unwrap()).unwrap()
}

fn fly(height_m: f64, east_m_s: f64, body: DragBody, steps: u32) -> RigidBody6Dof {
    let mut state = RigidBody6Dof {
        pos_ned: [0.0, 0.0, -height_m],
        vel_b: [0.0; 3],
        quat_nb: [1.0, 0.0, 0.0, 0.0],
        omega_b: [0.0; 3],
    };
    let layers = [WindLayer {
        height_agl_m: 0.0,
        north_m_s: 0.0,
        east_m_s,
    }];
    let wind = WindProfile::new(&layers).unwrap();
    let mut clock = SimClock {
        tick: 0,
        time_ns: 0,
        dt_ns: 10_000_000,
    };
    for _ in 0..steps {
        step_drag_body(&mut state, &mut clock, &body, &wind, 0.0).unwrap();
    }
    state
}

#[test]
fn one_step_is_pushed_downwind_and_falls_under_one_gravity() {
    let state = fly(100.0, 5.0, DragBody::new(1.0, 1.0).unwrap(), 1);
    assert!((state.vel_b[1] - 0.125 * rho(100.0)).abs() < 1e-12);
    assert!((state.vel_b[2] - 0.098_066_5).abs() < 1e-12);
}

#[test]
fn a_released_body_reaches_terminal_speed() {
    let state = fly(800.0, 0.0, DragBody::new(2.0, 0.6).unwrap(), 2000);
    let terminal = (2.0 * 2.0 * 9.80665 / (rho(-state.pos_ned[2]) * 0.6)).sqrt();
    assert!((state.vel_b[2] / terminal - 1.0).abs() < 0.01);
}
