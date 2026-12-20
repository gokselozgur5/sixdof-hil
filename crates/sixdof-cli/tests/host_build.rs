#![forbid(unsafe_code)]

use std::collections::{BTreeMap, BTreeSet, VecDeque};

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

#[derive(Clone, Copy, Debug, Eq, PartialEq)]
enum EdgeKind {
    Library,
    TestUtility,
}

#[derive(Clone, Debug)]
struct Edge {
    target: String,
    kind: EdgeKind,
}

type Graph = BTreeMap<String, Vec<Edge>>;

fn first_host_leak(graph: &Graph) -> Option<String> {
    for kernel in KERNELS {
        let mut seen = BTreeSet::new();
        let mut queue = VecDeque::from([kernel.to_owned()]);
        while let Some(package) = queue.pop_front() {
            if !seen.insert(package.clone()) {
                continue;
            }
            if package != kernel && HOST_CRATES.contains(&package.as_str()) {
                return Some(format!("{kernel} reaches host crate {package}"));
            }
            for edge in graph.get(&package).into_iter().flatten() {
                if edge.kind == EdgeKind::Library {
                    queue.push_back(edge.target.clone());
                }
            }
        }
    }
    None
}

#[test]
fn empty_library_graph_has_no_host_leak() {
    let mut graph = Graph::new();
    graph.insert(
        "sixdof-dynamics".to_owned(),
        vec![Edge {
            target: "allocation-counter".to_owned(),
            kind: EdgeKind::TestUtility,
        }],
    );
    assert_eq!(first_host_leak(&graph), None);
}
