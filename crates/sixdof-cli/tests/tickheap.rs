#![forbid(unsafe_code)]

use allocation_counter::measure;
use std::hint::black_box;

#[test]
fn counter_measures_a_transient_heap_allocation() {
    measure(|| {});
    let counts = measure(|| {
        let buffer = Box::new(black_box([0_u8; 64]));
        drop(black_box(buffer));
    });

    eprintln!("Transient allocation control: {counts:?}");
    assert!(counts.count_total > 0, "{counts:?}");
    assert!(counts.bytes_total >= 64, "{counts:?}");
    assert_eq!((counts.count_current, counts.bytes_current), (0, 0));
}
