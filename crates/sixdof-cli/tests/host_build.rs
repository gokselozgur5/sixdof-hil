#![forbid(unsafe_code)]

use serde_json::Value;
use std::{
    collections::{BTreeMap, BTreeSet, VecDeque},
    env,
    path::PathBuf,
    process::Command,
};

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

fn edge(target: &str, kind: EdgeKind) -> Edge {
    Edge {
        target: target.to_owned(),
        kind,
    }
}

#[test]
fn reverse_host_dependency_fails_and_test_utilities_pass() {
    let mut allowed = Graph::new();
    allowed.insert(
        "sixdof-dynamics".to_owned(),
        vec![edge("allocation-counter", EdgeKind::TestUtility)],
    );
    assert_eq!(first_host_leak(&allowed), None);

    let mut cli_reverse = Graph::new();
    cli_reverse.insert(
        "sixdof-dynamics".to_owned(),
        vec![edge("sixdof-cli", EdgeKind::Library)],
    );
    assert!(first_host_leak(&cli_reverse).is_some());

    let mut graphics_reverse = Graph::new();
    graphics_reverse.insert(
        "sixdof-env".to_owned(),
        vec![edge("wgpu", EdgeKind::Library)],
    );
    assert!(first_host_leak(&graphics_reverse).is_some());
}

fn workspace_manifest() -> PathBuf {
    PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../../Cargo.toml")
}

fn load_metadata() -> Value {
    let cargo = env::var("CARGO").unwrap_or_else(|_| "cargo".to_owned());
    let output = Command::new(cargo)
        .args([
            "metadata",
            "--offline",
            "--locked",
            "--format-version",
            "1",
            "--no-default-features",
            "--manifest-path",
        ])
        .arg(workspace_manifest())
        .output()
        .expect("invoke cargo metadata");
    assert!(
        output.status.success(),
        "cargo metadata failed: {}",
        String::from_utf8_lossy(&output.stderr)
    );
    serde_json::from_slice(&output.stdout).expect("parse cargo metadata")
}

#[test]
fn resolved_metadata_lists_every_simulation_kernel() {
    let metadata = load_metadata();
    let names: Vec<&str> = metadata["packages"]
        .as_array()
        .expect("packages")
        .iter()
        .filter_map(|package| package["name"].as_str())
        .collect();
    for kernel in KERNELS {
        assert!(names.contains(&kernel), "missing kernel {kernel}");
    }
}

fn graph_from_metadata(metadata: &Value) -> Graph {
    let mut names = BTreeMap::new();
    for package in metadata["packages"].as_array().expect("packages") {
        names.insert(
            package["id"].as_str().expect("id").to_owned(),
            package["name"].as_str().expect("name").to_owned(),
        );
    }

    let mut graph = Graph::new();
    for node in metadata["resolve"]["nodes"].as_array().expect("nodes") {
        let name = names[node["id"].as_str().expect("node id")].clone();
        let mut edges = Vec::new();
        for dep in node["deps"].as_array().expect("deps") {
            let target = names[dep["pkg"].as_str().expect("pkg")].clone();
            let kinds = dep["dep_kinds"].as_array().cloned().unwrap_or_default();
            let library = kinds
                .iter()
                .any(|kind| matches!(kind["kind"].as_str(), None | Some("normal" | "build")));
            edges.push(edge(
                &target,
                if library {
                    EdgeKind::Library
                } else {
                    EdgeKind::TestUtility
                },
            ));
        }
        graph.insert(name, edges);
    }
    graph
}

#[test]
fn library_kernels_resolve_without_viewer_or_runner_hosts() {
    let graph = graph_from_metadata(&load_metadata());
    for kernel in KERNELS {
        assert!(graph.contains_key(kernel), "missing kernel {kernel}");
    }
    assert_eq!(first_host_leak(&graph), None);
}
