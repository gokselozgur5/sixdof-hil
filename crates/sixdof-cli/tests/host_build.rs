#![forbid(unsafe_code)]

const KERNELS: [&str; 7] = [
    "sixdof-dynamics",
    "sixdof-env",
    "sixdof-faults",
    "sixdof-gnss-proto",
    "sixdof-hil-proto",
    "sixdof-sensors",
    "sixdof-vehicles",
];

const HOST_CRATES: [&str; 8] = [
    "sixdof-cli",
    "sixdof-viz",
    "glutin",
    "naga",
    "wasm-bindgen",
    "wgpu",
    "wgpu-core",
    "winit",
];

#[test]
fn kernel_and_host_crate_lists_are_disjoint() {
    for kernel in KERNELS {
        assert!(
            !HOST_CRATES.contains(&kernel),
            "{kernel} cannot be both a kernel and a host crate"
        );
    }
    assert!(HOST_CRATES.contains(&"sixdof-cli"));
    assert!(HOST_CRATES.contains(&"sixdof-viz"));
}
