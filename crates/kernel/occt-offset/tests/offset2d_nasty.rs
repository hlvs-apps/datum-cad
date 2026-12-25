// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! BRepOffsetAPI_MakeOffset on input that no design should have: wires that cross themselves, points that come twice,
//! distances that are no numbers, faces that are not planar. It may refuse, but not panic or run for ever.

use occt_brepadaptor::BRepAdaptorCurve;
use occt_brepbuilder::make_face::plane;
use occt_brepbuilder::make_wire::MakeWire;
use occt_brepbuilder::{MakeEdge, MakeFace, MakeVertex};
use occt_gp::{Ax2, Circ, Dir, Pln, Pnt, Trsf, Vec3};
use occt_offset::api::MakeWireOffset;
use occt_offset::JoinType;
use occt_topo::{topods, Builder, Edge, Explorer, Face, Location, Shape, ShapeEnum, Vertex, Wire};
use std::time::{Duration, Instant};

const JOINS: [JoinType; 3] = [JoinType::Arc, JoinType::Tangent, JoinType::Intersection];

fn xoy() -> Pln {
    Pln::from_pnt_dir(Pnt::new(0., 0., 0.), Dir::new(0., 0., 1.).unwrap())
}

/// A wire through the points, closed or not, put together without any check.
fn raw_wire(p: &[(f64, f64)], closed: bool) -> Wire {
    let v: Vec<Vertex> = p.iter().map(|p| MakeVertex::new(&Pnt::new(p.0, p.1, 0.))).collect();
    let w = Builder.make_wire();
    let n = if closed { v.len() } else { v.len() - 1 };
    for i in 0..n {
        let e = MakeEdge::from_vertices(&v[i], &v[(i + 1) % v.len()]);
        if let Some(e) = e.ok().and_then(|e| e.edge().ok().cloned()) {
            Builder.add(w.as_shape(), e.as_shape()).unwrap();
        }
    }
    w.set_closed(closed);
    w
}

fn face_of(wires: &[Shape]) -> Face {
    let f = Builder.make_face_loc(Some(plane(&xoy())), &Location::default(), 1e-7);
    for w in wires {
        Builder.add(f.as_shape(), w).unwrap();
    }
    f
}

fn circle_edge(r: f64, x: f64, y: f64, direct: bool) -> Edge {
    let ax = Ax2::new(Pnt::new(x, y, 0.), Dir::new(0., 0., if direct { 1. } else { -1. }).unwrap(), Dir::new(1., 0., 0.).unwrap());
    let c = MakeEdge::circle(&Circ::new(ax.unwrap(), r).unwrap());
    MakeEdge::curve(&c).unwrap().edge().unwrap().clone()
}

fn wire(e: &[Edge]) -> Wire {
    MakeWire::from_edges(e).unwrap().wire().unwrap().clone()
}

struct Rng(u64);
impl Rng {
    fn uniform(&mut self, a: f64, b: f64) -> f64 {
        self.0 = self.0.wrapping_mul(6364136223846793005).wrapping_add(1442695040888963407);
        a + (b - a) * ((self.0 >> 11) as f64 / (1u64 << 53) as f64)
    }
}

/// Runs it with every kind of corner; tells which call took too long.
fn try_all(f: &Face, ds: &[f64], slow: &mut Vec<String>, what: &str) {
    for join in JOINS {
        for &d in ds {
            for open in [false, true] {
                let start = Instant::now();
                let mut m = MakeWireOffset::from_face(f, join, open);
                let _ = m.perform(d, 0.);
                for e in Explorer::find(f.as_shape(), ShapeEnum::Edge) {
                    m.generated(&e);
                }
                if start.elapsed() > Duration::from_secs(30) {
                    slow.push(format!("{what} {join:?} {open} {d}: {:?}", start.elapsed()));
                }
            }
        }
    }
}

#[test]
fn wires_that_cross_themselves() {
    let mut g = Rng(5);
    let mut slow = Vec::new();
    for i in 0..150 {
        let n = g.uniform(2., 10.) as usize;
        let mut p: Vec<(f64, f64)> = (0..n).map(|_| (g.uniform(-10., 10.).round(), g.uniform(-10., 10.).round())).collect();
        if i % 5 == 0 {
            // A point twice, and a way there and back.
            p.push(p[0]);
            p.insert(1, p[0]);
        }
        let closed = raw_wire(&p, i % 4 != 0);
        let mut wires = vec![closed.as_shape().clone()];
        if i % 3 == 0 {
            wires.push(wire(&[circle_edge(3., g.uniform(-9., 9.), 1., i % 2 == 0)]).into_shape());
        }
        if i % 7 == 0 {
            wires.push(wires[0].clone());
        }
        let d = g.uniform(0.1, 4.);
        try_all(&face_of(&wires), &[d, -d], &mut slow, &format!("{p:?}"));
    }
    assert!(slow.is_empty(), "{}", slow.join("\n"));
}

#[test]
fn distances_that_are_none() {
    let mut slow = Vec::new();
    let square = raw_wire(&[(0., 0.), (10., 0.), (10., 10.), (0., 10.)], true);
    let hole = wire(&[circle_edge(2., 5., 5., false)]);
    let open = raw_wire(&[(0., 0.), (10., 0.), (10., 10.)], false);
    let ds = [0., 1e-300, 1e-9, 1e-7, 1.01e-7, 1e10, -1e10, 1e300, f64::NAN, f64::INFINITY, f64::NEG_INFINITY];
    for (n, w) in [("square", vec![square.clone()]), ("with a hole", vec![square, hole.clone()]), ("circle", vec![hole]), ("open", vec![open])] {
        let w: Vec<Shape> = w.into_iter().map(Wire::into_shape).collect();
        try_all(&face_of(&w), &ds, &mut slow, n);
    }
    assert!(slow.is_empty(), "{}", slow.join("\n"));
}

/// The faces of a cylinder: the ends are discs, the side is no plane. OCCT 8.0.2 crashes on the side.
#[test]
#[ignore = "fault: panics on a face that is not planar"]
fn faces_of_a_cylinder() {
    let mut slow = Vec::new();
    let mut c = occt_prim::api::MakeOneAxis::cylinder(5., 10.);
    for f in Explorer::find(c.solid().unwrap().as_shape(), ShapeEnum::Face) {
        try_all(&topods::face(&f).unwrap(), &[1., -1.], &mut slow, "a face of a cylinder");
    }
    assert!(slow.is_empty(), "{}", slow.join("\n"));
}

#[test]
fn faces_without_an_edge() {
    let mut slow = Vec::new();
    try_all(&face_of(&[]), &[1., -1.], &mut slow, "no wire");
    try_all(&face_of(&[Builder.make_wire().into_shape()]), &[1., -1.], &mut slow, "an empty wire");
    assert!(slow.is_empty(), "{}", slow.join("\n"));
    for join in JOINS {
        let mut m = MakeWireOffset::new();
        m.init_mode(join, false);
        assert!(m.perform(1., 0.).is_err());
        m.add_wire(&Builder.make_wire());
        let _ = m.perform(1., 0.);
        assert!(!m.is_done());
    }
}

/// A disc of radius 5, moved by 10 through a location of the face: the parallel has to lie about the same centre.
#[test]
#[ignore = "fault: a whole circle in a face with a location is moved twice, as in OCCT"]
fn a_disc_with_a_location() {
    let mut t = Trsf::new();
    t.set_translation(&Vec3::new(10., 0., 0.));
    let disc = MakeFace::surface_wire(&plane(&xoy()), &wire(&[circle_edge(5., 0., 0., true)]), true).unwrap();
    let disc = disc.face_result().unwrap().as_shape().moved(&Location::new(&t));
    let mut m = MakeWireOffset::from_face(&topods::face(&disc).unwrap(), JoinType::Arc, false);
    m.perform(1., 0.).unwrap();
    let e = topods::edge(Explorer::find(m.shape(), ShapeEnum::Edge).current()).unwrap();
    let c = BRepAdaptorCurve::new(&e).unwrap().circle().unwrap();
    assert!((c.radius() - 6.).abs() < 1e-9);
    let p = c.location();
    assert!((p.x() - 10.).hypot(p.y()) < 1e-9, "the centre is ({}, {}), not (10, 0)", p.x(), p.y());
}

/// A plate with a bore 4 from two sides. At 1 the parallel of the bore is a whole circle, at 2.5 it is cut by those of
/// the sides: the edge of the bore gives 1, 2 and again 2 edges in OCCT 8.0.2. Here a piece may be cut once more.
#[test]
#[ignore = "fault: the origin of the parallel of a bore is lost once the bore was cut in three"]
fn origin_of_the_parallel_of_a_bore() {
    let border = raw_wire(&[(0., 0.), (40., 0.), (40., 30.), (0., 30.)], true);
    let bore = circle_edge(4., 8., 8., false);
    let f = face_of(&[border.into_shape(), wire(std::slice::from_ref(&bore)).into_shape()]);
    let mut m = MakeWireOffset::from_face(&f, JoinType::Arc, false);
    let mut got = Vec::new();
    for d in [-1., -2.5, -2.5] {
        m.perform(d, 0.).unwrap();
        assert!(m.is_done());
        got.push(m.generated(bore.as_shape()).len());
    }
    assert!(got[0] == 1 && got[1] >= 2 && got[2] == got[1], "the bore gave {got:?} edges");
}
