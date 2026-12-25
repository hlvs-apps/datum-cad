// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! Where the rules that DEPARTURES.md lists for occt-mesh give less than OCCT's own: outlines with small loops, parameters
//! far beyond a surface; and an edge without an end.

use occt_brepbuilder::{make_face, MakeEdge, MakeFace, MakePolygon};
use occt_geom::BSplineCurve;
use occt_gp::{Ax3, Pln, Pnt, Pnt2d, Sphere};
use occt_mesh::data::FaceData;
use occt_mesh::{IncrementalMesh, Parameters, RangeSplitter, SplitterKind, AS_OCCT};
use occt_topo::{brep::tool as bt, Builder, Face};
use std::sync::atomic::Ordering;
use std::sync::{Arc, Mutex};

/// AS_OCCT holds for the whole program: one test at a time.
static ONE: Mutex<()> = Mutex::new(());

fn by_rules_of_occt<T>(is_occt: bool, f: impl FnOnce() -> T) -> T {
    AS_OCCT.store(is_occt, Ordering::Relaxed);
    let r = f();
    AS_OCCT.store(false, Ordering::Relaxed);
    r
}

struct Random(u64);

impl Random {
    fn uniform(&mut self, from: f64, to: f64) -> f64 {
        self.0 ^= self.0 << 13;
        self.0 ^= self.0 >> 7;
        self.0 ^= self.0 << 17;
        from + (to - from) * ((self.0 >> 11) as f64 / (1u64 << 53) as f64)
    }
}

type Outline = Vec<(f64, f64)>;

fn plane_face(p: &Outline) -> Face {
    let points: Vec<Pnt> = p.iter().map(|&(x, y)| Pnt::new(x, y, 0.0)).collect();
    let wire = MakePolygon::from_points(&points, true).unwrap().wire().unwrap().clone();
    let plane = make_face::plane(&Pln::new(Ax3::default()));
    MakeFace::surface_wire(&plane, &wire, true).unwrap().face_result().unwrap().clone()
}

/// The status, and the area of the triangles.
fn mesh(p: &Outline) -> (i32, f64) {
    let f = plane_face(p);
    let parameters = Parameters { deflection: 0.05, in_parallel: false, ..Parameters::default() };
    let status = IncrementalMesh::perform(&f, parameters).unwrap().status_flags();
    let Some(t) = bt::triangulation(&f).0 else { return (status, 0.0) };
    let t = t.read();
    let area = |&[a, b, c]: &[usize; 3]| {
        let [a, b, c] = [a, b, c].map(|n| t.nodes[n - 1]);
        ((b.x() - a.x()) * (c.y() - a.y()) - (c.x() - a.x()) * (b.y() - a.y())) / 2.0
    };
    (status, t.triangles.iter().map(area).sum::<f64>().abs())
}

fn area(p: &Outline) -> f64 {
    let next = p.iter().cycle().skip(1);
    p.iter().zip(next).map(|(a, b)| (a.0 * b.1 - b.0 * a.1) / 2.0).sum::<f64>().abs()
}

/// A triangle of 20 by 10, one side of which has a kink of 0.003 mm that crosses itself.
#[test]
fn a_kink_smaller_than_the_deflection() {
    let _one = ONE.lock().unwrap_or_else(|e| e.into_inner());
    let p =
        vec![(0.0, 0.0), (20.0, 0.0), (0.0, 10.0), (0.0, 5.297), (0.003, 5.31), (-0.001, 5.302), (0.002, 5.306)];
    let (_, occt) = by_rules_of_occt(true, || mesh(&p));
    let (status, ours) = by_rules_of_occt(false, || mesh(&p));
    assert!((occt - area(&p)).abs() < 0.01, "OCCT: {occt} for {}", area(&p));
    assert!(status == 0 && (ours - area(&p)).abs() < 0.01, "status {status}, {ours} for {}", area(&p));
}

/// Corners round the origin, and one to three small faults in the sides: a loop, a step back, a spike, two crossings.
fn outline(r: &mut Random) -> Outline {
    let n = r.uniform(5.0, 60.0).floor();
    let least = r.uniform(0.3, 0.95);
    let mut p: Outline = (0..n as usize)
        .map(|i| {
            let a = 2.0 * std::f64::consts::PI / n * (i as f64 + r.uniform(-0.3, 0.3));
            let q = 10.0 * r.uniform(least, 1.0);
            (q * a.cos(), q * a.sin())
        })
        .collect();
    let s = 0.05 * r.uniform(0.05, 1.0);
    for _ in 0..1 + r.uniform(0.0, 3.0) as usize {
        let i = r.uniform(0.0, p.len() as f64) as usize % p.len();
        let (a, b) = (p[i], p[(i + 1) % p.len()]);
        let l = (b.0 - a.0).hypot(b.1 - a.1);
        let (x, y) = ((b.0 - a.0) / l, (b.1 - a.1) / l);
        let m = l * r.uniform(0.3, 0.7);
        let at = |t: f64, h: f64| (a.0 + x * (m + t * s) - y * h * s, a.1 + y * (m + t * s) + x * h * s);
        let fault = match r.uniform(0.0, 4.0) as usize {
            0 => vec![at(0.0, 0.0), at(1.0, 1.0), at(1.0, -1.0), at(0.0, 0.3)],
            1 => vec![at(1.0, 0.0), at(0.0, 0.2)],
            2 => vec![at(0.0, 0.0), at(0.0, 1.0), at(0.0, 0.0001)],
            _ => vec![at(0.0, 1.0), at(2.0, -1.0), at(-1.0, -0.5), at(3.0, 0.0)],
        };
        p.splice(i + 1..i + 1, fault);
    }
    p
}

/// No face stays empty that has triangles by OCCT's rules.
#[test]
fn outlines_with_small_loops() {
    let _one = ONE.lock().unwrap_or_else(|e| e.into_inner());
    let mut r = Random(4711);
    let mut empty = Vec::new();
    for i in 0..1000 {
        let p = outline(&mut r);
        let (_, occt) = by_rules_of_occt(true, || mesh(&p));
        let (status, ours) = by_rules_of_occt(false, || mesh(&p));
        if occt > 0.0 && ours == 0.0 {
            empty.push(format!("{i}: {} corners, status {status}, OCCT {occt} for {}", p.len(), area(&p)));
        }
    }
    assert!(empty.is_empty(), "{} faces without triangles:\n{}", empty.len(), empty.join("\n"));
}

/// The outline of a face on a ball that goes to 10000 rad in one corner (a damaged pcurve). OCCT keeps the nodes on the
/// ball. With 2147483647 there, one number of a .brep file, the nodes fill the memory and the program ends.
#[test]
fn an_outline_far_beyond_a_ball() {
    let _one = ONE.lock().unwrap_or_else(|e| e.into_inner());
    let ball = make_face::sphere(&Sphere::new(Ax3::default(), 10.0).unwrap());
    let mut face = FaceData::new(MakeFace::surface(&ball, 1e-7).unwrap().face_result().unwrap().clone());
    face.deflection = 0.1;
    let parameters = Parameters { deflection: 0.1, ..Parameters::default() };
    let nodes = |is_occt| {
        by_rules_of_occt(is_occt, || {
            let mut splitter = RangeSplitter::new(SplitterKind::Sphere, &face, &parameters).unwrap();
            for (u, v) in [(0.0, 0.0), (2.0, 0.0), (2.0, 1.2), (1.0, 1e4), (0.0, 1.2)] {
                splitter.add_point(&Pnt2d::new(u, v));
            }
            splitter.adjust_range().unwrap();
            splitter.generate_surface_nodes(&face, 0, &[], &parameters).unwrap().len()
        })
    };
    let (occt, ours) = (nodes(true), nodes(false));
    assert!(ours < 100 * occt, "{ours} nodes, {occt} by OCCT's rules");
}

/// Edges on splines whose range has no end, or whose last knot is very far away: one number of a .brep file. OCCT crashes,
/// never ends or fills the memory.
#[test]
fn an_edge_without_an_end_is_an_error() {
    let _one = ONE.lock().unwrap_or_else(|e| e.into_inner());
    for is_closed in [false, true] {
        let poles = (0..8).map(|i| Pnt::new((i as f64 * 0.8).cos(), (i as f64 * 0.8).sin(), 0.0)).collect();
        let (nb, mults) = if is_closed { (9, vec![1; 9]) } else { (6, vec![4, 1, 1, 1, 1, 4]) };
        let knots: Vec<f64> = (0..nb).map(f64::from).collect();
        let spline = BSplineCurve::new(poles, knots, mults, 3, is_closed).unwrap();
        let curve = Arc::new(spline.clone().into());
        for end in [1e100, f64::INFINITY, f64::NAN] {
            let edge = MakeEdge::curve(&curve).unwrap().edge().unwrap().clone();
            Builder.range(&edge, 2.0, end, false).unwrap();
            let mesh = IncrementalMesh::perform(&edge, Parameters { in_parallel: false, ..Parameters::default() });
            assert!(mesh.is_err() || mesh.is_ok_and(|m| m.status_flags() != 0), "closed {is_closed}, to {end}");
        }
        for last in [1e6, 1e300, 1.7e308] {
            let mut spline = spline.clone();
            spline.set_knot(nb, last).unwrap();
            for end in [None, Some(3.0)] {
                let edge = MakeEdge::curve(&Arc::new(spline.clone().into())).unwrap().edge().unwrap().clone();
                end.into_iter().for_each(|end| Builder.range(&edge, 2.0, end, false).unwrap());
                // Any end will do, but there has to be one.
                let _ = IncrementalMesh::perform(&edge, Parameters { in_parallel: false, ..Parameters::default() });
            }
        }
    }
}
