// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! `generated` of BRepOffsetAPI_MakeOffset, held against what it means: each edge of a parallel comes from one edge or
//! corner of the input, and lies at the distance from that one.

use occt_brepadaptor::BRepAdaptorCurve;
use occt_gp::Pnt;
use occt_offset::api::MakeWireOffset;
use occt_offset::JoinType;
use occt_testkit::golden;
use occt_topo::brep::tool as bt;
use occt_topo::{brep_tools, topods, Explorer, Shape, ShapeEnum};

fn middle(e: &Shape) -> Pnt {
    let c = BRepAdaptorCurve::new(&topods::edge(e).unwrap()).unwrap();
    c.d0(0.43 * c.first_parameter() + 0.57 * c.last_parameter()).unwrap()
}

/// The distance of a point from an edge (by points on it) or a corner, and how far that may be off.
fn distance(p: &Pnt, s: &Shape) -> (f64, f64) {
    if s.shape_type() == ShapeEnum::Vertex {
        return (p.distance(&bt::pnt(&topods::vertex(s).unwrap())), 1e-5);
    }
    let c = BRepAdaptorCurve::new(&topods::edge(s).unwrap()).unwrap();
    const N: usize = 4000;
    let at = |i: usize| c.d0(c.first_parameter() + (c.last_parameter() - c.first_parameter()) * i as f64 / N as f64).unwrap();
    let (mut best, mut near) = (f64::MAX, 0);
    for i in 0..=N {
        let d = p.distance(&at(i));
        if d < best {
            (best, near) = (d, i);
        }
    }
    let step = at(near).distance(&at(if near == N { N - 1 } else { near + 1 }));
    (best, 1e-5 + step * step / best.max(1e-9) + 0.25 * step)
}

fn check(family: &str) {
    let (mut n, mut edges, mut bad) = (0, 0, Vec::new());
    for c in golden(&format!("offset2d_check_{family}")) {
        let face = topods::face(&brep_tools::read(c["face"].as_str().unwrap()).unwrap().shape).unwrap();
        // Some faces are parallels that OCCT made with edges millimetres beside their vertices.
        let loosest = Explorer::find(face.as_shape(), ShapeEnum::Vertex).map(|v| bt::tolerance_vertex(&topods::vertex(&v).unwrap())).fold(0., f64::max);
        if loosest > 0.1 {
            continue;
        }
        for r in c["r"].as_array().unwrap() {
            if r["kind"] != 0 || r["join"] != 0 || r["open"] == true {
                continue;
            }
            let d = r["d"].as_f64().unwrap();
            let mut m = MakeWireOffset::from_face(&face, JoinType::Arc, false);
            m.perform(d, 0.).unwrap();
            if !m.is_done() {
                continue;
            }
            n += 1;
            let label = format!("{} {d}", c["name"].as_str().unwrap());
            let result: Vec<Shape> = Explorer::find(m.shape(), ShapeEnum::Edge).collect();
            let mut seen = vec![0; result.len()];
            let mut asked: Vec<Shape> = Vec::new();
            let mut far = 0f64;
            for s in [ShapeEnum::Edge, ShapeEnum::Vertex].into_iter().flat_map(|k| Explorer::find(face.as_shape(), k)) {
                if asked.iter().any(|a| a.is_same(&s)) {
                    continue;
                }
                for g in m.generated(&s) {
                    match result.iter().position(|e| e.is_same(&g)) {
                        Some(i) => seen[i] += 1,
                        None => bad.push(format!("{label}: an edge that is not in the parallel")),
                    }
                    let (x, tol) = distance(&middle(&g), &s);
                    if (x - d.abs()).abs() > tol + 0.02 * d.abs() {
                        far = far.max((x - d.abs()).abs());
                    }
                }
                asked.push(s);
            }
            edges += result.len();
            let (none, twice) = (seen.iter().filter(|s| **s == 0).count(), seen.iter().filter(|s| **s > 1).count());
            if none + twice > 0 || far > 0. {
                bad.push(format!("{label}: of {} edges {none} have no origin, {twice} have two, {far:.2e} off", result.len()));
            }
        }
    }
    println!("{family}: {n} parallels with {edges} edges, {} wrong", bad.len());
    assert!(n > 0 && bad.is_empty(), "{}", bad.join("\n"));
}

macro_rules! families {
    ($($why:literal: $($name:ident)*;)*) => { $($(
        #[test]
        #[ignore = $why]
        fn $name() {
            check(stringify!($name));
        }
    )*)* };
}
families! {
    "needs OCCT_GOLDENS": housings gears plates booleans curves covers ribs bosses slots threads odd grid sizes again solids;
}
