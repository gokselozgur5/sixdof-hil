use sixdof_demo::{scenario::from_toml, DemoError};
use sixdof_faults::ReplayGap;

const SHIPPED: &str = include_str!("../../../scenarios/crosswind_gnss_denied.toml");

#[test]
fn shipped_file_gives_one_unavailable_rule() {
    let scenario = from_toml(SHIPPED).unwrap();
    let rules = scenario.outage_rules().unwrap();
    assert_eq!(rules.len(), 1);
    let interval = rules[0].interval;
    assert_eq!((interval.start(), interval.end()), (3000, 4500));
    assert_eq!(rules[0].replacement, ReplayGap::Unavailable);
    assert_eq!(scenario.wind_layers().len(), 2);
}

#[test]
fn bad_input_is_rejected() {
    let edit = |from: &str, to: &str| from_toml(&SHIPPED.replacen(from, to, 1));
    for (from, to) in [
        ("\"crosswind-gnss-denied\"", "\"a/b\""),
        ("= 3000\nend_tick = 4500", "= 4500\nend_tick = 3000"),
        ("gnss_period_ticks = 20", "gnss_period_ticks = 0"),
    ] {
        assert!(
            matches!(edit(from, to), Err(DemoError::Scenario(_))),
            "{to}"
        );
    }
    let unknown = edit("mass_kg", "mass = 2.0\nmass_kg");
    assert!(matches!(unknown, Err(DemoError::Toml(_))));
}
