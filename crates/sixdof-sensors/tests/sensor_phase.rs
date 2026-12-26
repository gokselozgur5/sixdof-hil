//! Independent sample phases through the sensor wrappers. Times are in ms.

const TICKS: u64 = 1_000;

/// A tick ending at `t` emits if a deadline `first + k * period` lies in
/// `(t - tick, t]` and is later than the start time.
fn reference(period: u64, tick: u64, first: u64, start: u64) -> Vec<u64> {
    let ends = (1..=TICKS).map(|n| start + n * tick);
    ends.filter(|&t| {
        (0..=t / period)
            .map(|k| first + k * period)
            .any(|d| d + tick > t && d <= t && d > start)
    })
    .collect()
}

#[test]
fn reference_matches_the_listed_rows() {
    assert_eq!(reference(4, 1, 4, 0)[..3], [4, 8, 12]);
    assert_eq!(reference(4, 1, 6, 0)[..3], [6, 10, 14]);
    assert_eq!(reference(4, 1, 4, 4)[..3], [8, 12, 16]);
    assert_eq!(reference(10, 3, 10, 0)[..4], [12, 21, 30, 42]);
    assert_eq!(reference(10, 3, 14, 0)[..4], [15, 24, 36, 45]);
}
