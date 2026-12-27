use sixdof_demo::record::{record, Recording};
use sixdof_demo::scenario::from_toml;

fn run(ticks: u64, height_m: f64) -> Recording {
    let text = format!(
        "name = 'case'\ntime_step_ns = 10000000\nduration_ticks = {ticks}\n\
         record_every_ticks = 25\ngnss_period_ticks = 10\nmass_kg = 2.0\ndrag_area_m2 = 0.6\n\
         release_height_m = {height_m:?}\nrelease_velocity_ned_m_s = [0.0, 0.0, 0.0]\n\
         ground_altitude_m = 0.0\nwind = [{{ height_agl_m = 0.0, north_m_s = 0.0, east_m_s = 0.0 }}]\n\
         outage = [{{ start_tick = 30, end_tick = 50, mode = 'unavailable' }},\n\
         {{ start_tick = 70, end_tick = 80, mode = 'hold_last' }}]\n\
         position_ramp = [{{ start_tick = 50, end_tick = 71, rate_ned_m_s = [0.0, 2.0, 0.0] }}]"
    );
    record(&from_toml(&text).unwrap()).unwrap()
}

fn truth_ticks(r: &Recording) -> Vec<u64> {
    r.truth.iter().map(|row| row.t_ns / r.dt_ns).collect()
}

#[test]
fn gnss_rows_apply_the_ramp_before_availability() {
    let r = run(100, 1000.0);
    let status: Vec<_> = r.gnss.iter().map(|g| g.status).collect();
    let expected = "fresh fresh none none fresh fresh held fresh fresh fresh";
    assert_eq!(status.join(" "), expected);
    for (i, g) in r.gnss.iter().enumerate() {
        let east = [(5, 0.2), (6, 0.4)].iter().find(|e| e.0 == i);
        assert!((g.offset_ned[1] - east.map_or(0.0, |e| e.1)).abs() < 1e-12);
        let spoofed = std::array::from_fn(|k| g.truth_pos_ned[k] + g.offset_ned[k]);
        match g.status {
            "fresh" => assert_eq!(g.pos_ned, Some(spoofed)),
            "held" => assert_eq!(g.pos_ned, r.gnss[i - 1].pos_ned),
            _ => assert_eq!(g.pos_ned, None),
        }
    }
}

#[test]
fn truth_rows_and_end_reason() {
    let full = run(100, 1000.0);
    assert_eq!(truth_ticks(&full), [0, 25, 50, 75, 100]);
    assert_eq!(full.end_reason, "duration");
    assert_eq!(truth_ticks(&run(90, 1000.0)), [0, 25, 50, 75, 90]);
    let low = run(1000, 1.0);
    let last = low.truth.last().unwrap();
    assert_eq!(low.end_reason, "ground");
    assert!(last.t_ns < 1_000_000_000 && (0.0..=0.1).contains(&last.pos_ned[2]));
}
