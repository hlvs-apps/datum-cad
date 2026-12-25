// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! The triangles cover each face once, on the shapes of oracle/meshcheck_cuts.cpp and with the rules of DEPARTURES.md. That
//! needs no answer of another kernel. Shapes that failed are in goldens/meshcheck_second.json and meshcheck_near.json
//! (`meshcheck cases`, EMBED set).

mod common;
#[path = "common/check.rs"]
mod check;

use occt_geom::geom2d::GeomCurve2d;
use occt_topo::brep::tool as bt;
use occt_topo::{brep_tools, Edge, Explorer, Face, Orientation, Shape, ShapeEnum};
use std::collections::BTreeMap;
use std::sync::atomic::{AtomicUsize, Ordering};
use std::sync::Mutex;

type Case = serde_json::Value;

/// Runs `wrong` on the cases on several threads and gives what it found.
fn all(cases: &[Case], wrong: impl Fn(&Case) -> Option<String> + Sync) -> Vec<String> {
    let next = AtomicUsize::new(0);
    let bad = Mutex::new(Vec::new());
    std::thread::scope(|scope| {
        for _ in 0..8 {
            scope.spawn(|| loop {
                let Some(c) = cases.get(next.fetch_add(1, Ordering::Relaxed)) else { break };
                if let Some(w) = wrong(c) {
                    bad.lock().unwrap().push(w);
                }
            });
        }
    });
    bad.into_inner().unwrap()
}

/// How many triangles of a face turn the other way in its parameters than most do, and how many sides of triangles
/// do not match the edges of the face, each as often and in the way that it runs. No kernel is needed to know that both
/// have to be 0: then the triangles cover what the edges run round, once.
fn uncovered(f: &Face) -> Option<(usize, usize)> {
    let f = f.oriented(Orientation::Forward);
    let (Some(handle), l) = bt::triangulation(&f) else { return None };
    let t = handle.read();
    let uv = |n: usize| t.uv_nodes[n - 1];
    let mut sides: BTreeMap<(usize, usize), i64> = BTreeMap::new();
    let mut add = |a: usize, b: usize, n: i64| {
        if a != b {
            *sides.entry((a.min(b), a.max(b))).or_default() += if a < b { n } else { -n };
        }
    };
    let turns = |&[a, b, c]: &[usize; 3]| {
        let ([ax, ay], [bx, by], [cx, cy]) = ([uv(a).x(), uv(a).y()], [uv(b).x(), uv(b).y()], [uv(c).x(), uv(c).y()]);
        (bx - ax) * (cy - ay) - (cx - ax) * (by - ay)
    };
    let size = |of: fn(&occt_gp::Pnt2d) -> f64| {
        let (least, most) = t.uv_nodes.iter().map(of).fold((f64::MAX, f64::MIN), |(a, b), v| (a.min(v), b.max(v)));
        most - least
    };
    let tiny = 1e-12 * size(|p| p.x()) * size(|p| p.y());
    let left = t.triangles.iter().filter(|t| turns(t) > tiny).count();
    let right = t.triangles.iter().filter(|t| turns(t) < -tiny).count();
    for &[a, b, c] in &t.triangles {
        [(a, b), (b, c), (c, a)].into_iter().for_each(|(a, b)| add(a, b, if left >= right { 1 } else { -1 }));
    }
    for e in Explorer::new(&f, ShapeEnum::Edge, ShapeEnum::Shape).map(Edge::from_shape_unchecked) {
        let way = match e.orientation() {
            Orientation::Forward => -1,
            Orientation::Reversed => 1,
            _ => continue,
        };
        // The two polygons of a seam come in any order: the one on the curve of this side counts.
        let polygons = [&e, &e.reversed()].map(|e| bt::polygon_on_triangulation(e, Some(&handle), &l));
        let curve = bt::curve_on_surface(&e, &f).0;
        let far = |p: &occt_topo::poly::PolygonOnTriangulation| -> f64 {
            let Some(c) = &curve else { return 0.0 };
            p.nodes.iter().zip(&p.parameters).map(|(&n, &at)| c.d0(at).map_or(0.0, |q| q.distance(&uv(n)))).sum()
        };
        let Some(p) = polygons.into_iter().flatten().min_by(|a, b| far(a).total_cmp(&far(b))) else { return Some((0, usize::MAX)) };
        p.nodes.windows(2).for_each(|w| add(w[0], w[1], way));
    }
    Some((left.min(right), sides.values().filter(|&&n| n != 0).count()))
}

/// The faces with triangles missing, too many or turned.
fn wrong_faces(s: &Shape) -> Vec<usize> {
    let is_wrong = |f: &Face| uncovered(f).is_none_or(|(turned, open)| turned + open > 0);
    common::faces(s).enumerate().filter(|(_, f)| is_wrong(f)).map(|(i, _)| i).collect()
}

fn stored(file: &str) -> (Shape, String) {
    stored_in("meshcheck_second", file)
}

fn stored_in(golden: &str, file: &str) -> (Shape, String) {
    let cases = occt_testkit::golden(golden);
    let of = |key: &str| cases.iter().find(|c| c["file"] == file && c[key].is_string()).unwrap()[key].as_str().unwrap().to_string();
    (brep_tools::read(&of("brep")).unwrap().shape, of("spec"))
}

/// By OCCT's rules faces of the same shape have triangles, or the right ones.
fn right_as_occt_has_it(file: &str) {
    let (mut s, spec) = stored(file);
    let status = check::run(&mut s, &spec);
    let bare: Vec<usize> = common::faces(&s).enumerate().filter(|(_, f)| bt::triangulation(f).0.is_none()).map(|(i, _)| i).collect();
    assert!(status == 0 && bare.is_empty(), "{file}: status {status}, faces {bare:?} have no triangles");
}

/// A bolt with a thread cut into it, from BRepAlgoAPI_Cut. BRepCheck does not accept the body, but OCCT covers its wall.
#[test]
fn the_wall_of_a_bolt_with_a_thread() {
    right_as_occt_has_it("thread-cut");
}

/// Delabella, on long teeth on a turned spline. OCCT has 2847 triangles and leaves out about three.
#[test]
fn teeth_on_a_turned_spline_with_delabella() {
    right_as_occt_has_it("rows-on-a-turned-spline");
}

/// A wrong body, made of two that lie in each other: the outlines of its faces run over each other. No face stays empty.
#[test]
#[ignore = "needs OCCT_GOLDENS"]
fn faces_with_crossed_outlines_have_triangles() {
    let file = occt_testkit::golden_path("mesh_corpus").with_extension("").join("single-222-fused.brep");
    let text = std::fs::read_to_string(file).unwrap();
    for d in [0.01, 0.02, 0.05, 0.1, 0.2, 0.5, 1.0] {
        let mut s = brep_tools::read(&text).unwrap().shape;
        let status = check::run(&mut s, &format!("D{d}A0.5d{d}a0.5S"));
        assert_eq!((status, check::measure(&s).bare), (0, 0), "deflection {d}");
    }
}

/// Edges that run beside each other: a crescent 0.006 mm wide, and cones with one tangent plane, cut and fused. Their
/// coarse polygons cross at a small angle. OCCT fills the disk that the crescent goes round, and leaves out triangles of
/// the cones, both with the status 0.
#[test]
fn edges_beside_each_other() {
    let faults = |file: &str, d: f64| {
        let (mut s, _) = stored_in("meshcheck_near", file);
        let status = check::run(&mut s, &format!("D{d}A0.5d{d}a0.5S"));
        let m = check::measure(&s);
        let wrong = wrong_faces(&s);
        let is_right = status == 0 && wrong.is_empty() && m.open_sides == 0;
        let volume = if file == "moon-175" { (m.volume - 0.26141382376911348).abs() / 0.26 } else { 0.0 };
        (!is_right || volume > 0.01).then(|| format!("{file} at {d}: status {status}, faces {wrong:?}, {m:?}"))
    };
    let mut bad: Vec<_> = [0.0096, 0.00966, 0.01, 0.05].into_iter().filter_map(|d| faults("moon-175", d)).collect();
    for file in ["pairs-cones-004-fuse", "pairs-cones-020-cut", "pairs-cones-046-fuse"] {
        bad.extend([0.02, 0.05, 0.1, 0.2, 0.3].into_iter().filter_map(|d| faults(file, d)));
    }
    assert!(bad.is_empty(), "{}", bad.join("\n"));
}

/// Delabella, on a valid body of 0.02 mm. OCCT leaves out a few triangles.
#[test]
fn a_tiny_cut_body_with_delabella() {
    let (mut s, spec) = stored("tiny-cut");
    let status = check::run(&mut s, &spec);
    let (area, right) = (check::measure(&s).surface, 0.00058717600578372736);
    let wrong = wrong_faces(&s);
    assert!(status != 0 || (area - right).abs() < 0.01 * right, "status 0, area {area} for {right}, wrong faces {wrong:?}");
}

/// The sizes of the deflections that the test below takes, as parts of the size of the shape.
const PARTS: [f64; 3] = [0.002, 0.01, 0.03];

/// Valid bodies, and faces with long teeth, spirals and holes on curved surfaces. In OCCT the end face of the bolt thread-6
/// loses half of its triangles, and cut-356 has a face without any.
#[test]
#[ignore = "needs OCCT_GOLDENS"]
fn faces_are_covered_once() {
    let folder = occt_testkit::golden_path("meshcheck_cuts").with_extension("");
    let known = std::fs::read_to_string(folder.join("known.tsv")).unwrap();
    let rows: Vec<Case> = known.lines().map(|l| l.split('\t').collect::<Vec<_>>().into()).collect();
    let bad = all(&rows, |row| {
        let (file, size) = (row[0].as_str().unwrap(), row[3].as_str().unwrap().parse::<f64>().unwrap());
        let is_body = !row[2].as_str().unwrap().starts_with('-');
        if !(is_body || file.starts_with("rows")) {
            return None;
        }
        let text = std::fs::read_to_string(folder.join(format!("{file}.brep"))).unwrap();
        let wrong: Vec<_> = PARTS
            .into_iter()
            .filter_map(|part| {
                let d = part * size;
                let mut s = brep_tools::read(&text).unwrap().shape;
                let status = check::run(&mut s, &format!("D{d:.9}A0.5d{d:.9}a0.5S"));
                let wrong = wrong_faces(&s);
                (!wrong.is_empty()).then(|| format!("{file} at {d}: status {status}, faces {wrong:?}"))
            })
            .collect();
        (!wrong.is_empty()).then(|| wrong.join("\n"))
    });
    assert!(bad.is_empty(), "{} shapes:\n{}", bad.len(), bad.join("\n"));
}
