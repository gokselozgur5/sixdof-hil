#![forbid(unsafe_code)]

use allocation_counter::measure;
use std::hint::black_box;

#[test]
fn counter_detects_a_transient_allocation() {
    measure(|| {});
    let counts = measure(|| {
        let allocation = Box::new(black_box([0_u8; 64]));
        drop(black_box(allocation));
    });

    assert!(counts.count_total > 0, "{counts:?}");
    assert!(counts.bytes_total >= 64, "{counts:?}");
    assert_eq!((counts.count_current, counts.bytes_current), (0, 0));
}
