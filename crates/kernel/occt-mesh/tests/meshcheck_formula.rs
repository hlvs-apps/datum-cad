// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! Meshes against what needs no kernel: the volume and the surface of a body by a formula, triangles that close up, and
//! the same mesh on any number of threads. The bodies and their numbers are from oracle/meshcheck_gen.cpp.

mod common;
#[path = "common/check.rs"]
mod check;

use occt_mesh::{IncrementalMesh, Parameters};
use occt_topo::{brep_tools, Shape};

struct Body {
    name: String,
    text: String,
    volume: f64,
    surface: f64,
    size: f64,
}

/// The bodies whose volume is known.
fn bodies() -> Vec<Body> {
    let number = |c: &serde_json::Value, k: &str| c[k].as_f64().unwrap();
    occt_testkit::golden("meshcheck_small")
        .iter()
        .filter(|c| c["brep"].is_string() && c["volume"] != -1.0)
        .map(|c| Body {
            name: c["file"].as_str().unwrap().into(),
            text: c["brep"].as_str().unwrap().into(),
            volume: number(c, "volume"),
            surface: number(c, "surface"),
            size: number(c, "size"),
        })
        .collect()
}

fn shape(b: &Body) -> Shape {
    brep_tools::read(&b.text).unwrap().shape
}

#[test]
fn volume_and_surface_follow_the_formula() {
    let mut bad = Vec::new();
    let mut n = 0;
    for b in bodies() {
        for part in [1e-2, 1e-3, 3e-4] {
            let d = b.size * part;
            for spec in [format!("D{d:.9}A0.5d{d:.9}a0.5S"), format!("D{d:.9}A0.5"), format!("D{d:.9}A0.5v")] {
                let mut s = shape(&b);
                let status = check::run(&mut s, &spec);
                let m = check::measure(&s);
                n += 1;
                // No point of a mesh is further from the surface than the deflection. (Twice: OCCT keeps to it roughly.)
                let is_right = status == 0
                    && m.bare == 0
                    && m.open_sides == 0
                    && (m.volume - b.volume).abs() <= 2.0 * d * b.surface + 1e-9 * b.size.powi(3)
                    && (part > 2e-3 || (m.surface - b.surface).abs() <= 0.02 * b.surface);
                if !is_right {
                    bad.push(format!("{} {spec}: status {status}, {m:?} for volume {}, surface {}", b.name, b.volume, b.surface));
                }
            }
        }
    }
    println!("{n} meshes");
    assert!(bad.is_empty(), "{} of {n} are wrong:\n{}", bad.len(), bad.join("\n"));
}

#[test]
fn threads_do_not_change_the_mesh() {
    occt_parallel::set_threads(8);
    for b in bodies() {
        let mesh = |in_parallel| {
            let s = shape(&b);
            let p = Parameters { deflection: b.size * 1e-3, in_parallel, ..Parameters::default() };
            IncrementalMesh::perform(&s, p).unwrap();
            check::part_hashes(&s)
        };
        assert_eq!(mesh(true), mesh(false), "{}", b.name);
    }
}

/// Several threads mesh, read and clean one shape. What each finds is a whole mesh or none.
#[test]
fn one_shape_on_many_threads() {
    let b = bodies().into_iter().find(|b| b.name.starts_with("cylinder")).unwrap();
    let s = shape(&b);
    std::thread::scope(|scope| {
        for k in 0..8 {
            let s = s.clone();
            let size = b.size;
            scope.spawn(move || {
                for i in 0..30 {
                    match (k + i) % 4 {
                        0 => brep_tools::clean(&s, k % 2 == 0).unwrap(),
                        1 => {
                            check::measure(&s);
                        }
                        _ => {
                            let p = Parameters { deflection: size / (20.0 + (k * i) as f64), ..Parameters::default() };
                            IncrementalMesh::perform(&s, p).unwrap();
                        }
                    }
                }
            });
        }
    });
    // Alone again.
    brep_tools::clean(&s, true).unwrap();
    let mut last = s.clone();
    assert_eq!(check::run(&mut last, &format!("D{:.6}A0.5", b.size * 1e-3)), 0);
    let m = check::measure(&last);
    assert_eq!((m.bare, m.open_sides), (0, 0));
}

/// A meshed body as B-splines takes its mesh along, also where a face is a B-spline already: the nodes stay. Where a
/// vertex had to get a larger tolerance the new body has no mesh, as in OCCT, whose BRepTools_ReShape drops it.
#[test]
fn a_mesh_goes_through_the_conversion_to_splines() {
    let (mut kept, mut dropped) = (0, 0);
    for b in bodies() {
        let mut s = shape(&b);
        assert_eq!(check::run(&mut s, &format!("D{:.9}A0.5", b.size * 1e-2)), 0, "{}", b.name);
        let before = check::measure(&s);
        assert_eq!(check::run(&mut s, "nurbs"), 0, "{}", b.name);
        let after = check::measure(&s);
        if after.triangles == 0 {
            dropped += 1;
            continue;
        }
        kept += 1;
        assert_eq!((after.bare, after.open_sides, after.triangles), (0, 0, before.triangles), "{}", b.name);
        assert!((after.volume - before.volume).abs() < 1e-9 * b.size.powi(3), "{}", b.name);
    }
    println!("{kept} bodies with their mesh, {dropped} without");
    assert!(kept > 10 * dropped);
}
