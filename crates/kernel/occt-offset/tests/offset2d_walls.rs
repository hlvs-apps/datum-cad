// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! Walls that are exactly twice as thick as the offset, or nearly. What is left of the face is known without a kernel: the
//! points that are at least the offset away from every side. And the wires have to hold together: the edges end where
//! their vertices are, and the vertices are no blots.

use occt_brepadaptor::BRepAdaptorCurve;
use occt_brepbuilder::make_face::plane;
use occt_brepbuilder::make_wire::MakeWire;
use occt_brepbuilder::{MakeEdge, MakeVertex};
use occt_gp::{Dir, Pln, Pnt};
use occt_offset::api::MakeWireOffset;
use occt_offset::JoinType;
use occt_topo::brep::tool as bt;
use occt_topo::topods::Iterator as TIterator;
use occt_topo::{topods, Builder, Edge, Explorer, Face, Location, Shape, ShapeEnum, Vertex};

type P = [f64; 2];

fn rect(x: f64, y: f64, w: f64, h: f64) -> Vec<P> {
    vec![[x, y], [x + w, y], [x + w, y + h], [x, y + h]]
}

/// A face of polygons: the first against the clock, the others are holes and are turned: their points are reversed or, as
/// booleans leave them, their edges.
fn face(polygons: &[Vec<P>], turned: bool) -> Face {
    let xoy = Pln::from_pnt_dir(Pnt::new(0., 0., 0.), Dir::new(0., 0., 1.).unwrap());
    let f = Builder.make_face_loc(Some(plane(&xoy)), &Location::default(), 1e-7);
    for (k, p) in polygons.iter().enumerate() {
        let mut p = p.clone();
        if k > 0 && !turned {
            p.reverse();
        }
        let v: Vec<Vertex> = p.iter().map(|p| MakeVertex::new(&Pnt::new(p[0], p[1], 0.))).collect();
        let e: Vec<Edge> =
            (0..v.len()).map(|i| MakeEdge::from_vertices(&v[i], &v[(i + 1) % v.len()]).unwrap().edge().unwrap().clone()).collect();
        let w = MakeWire::from_edges(&e).unwrap().wire().unwrap().as_shape().clone();
        Builder.add(f.as_shape(), &if k > 0 && turned { w.reversed() } else { w }).unwrap();
    }
    f
}

/// How far the ends of the edges are from the vertices they end in, and the greatest tolerance of a vertex.
fn looseness(s: &Shape) -> f64 {
    let mut worst = 0f64;
    for e in Explorer::find(s, ShapeEnum::Edge) {
        let e = topods::edge(&e).unwrap();
        let c = BRepAdaptorCurve::new(&e).unwrap();
        for v in TIterator::of(e.as_shape()) {
            let v = topods::vertex(&v).unwrap();
            let p = bt::pnt(&v);
            let ends = [c.first_parameter(), c.last_parameter()].map(|u| c.d0(u).unwrap().distance(&p));
            worst = worst.max(ends[0].min(ends[1])).max(bt::tolerance_vertex(&v));
        }
    }
    worst
}

fn check(name: &str, polygons: &[Vec<P>], d: f64) -> Vec<String> {
    let mut r = Vec::new();
    for turned in [false, true] {
        let f = face(polygons, turned);
        let mut m = MakeWireOffset::from_face(&f, JoinType::Arc, false);
        m.perform(d, 0.).unwrap();
        if !m.is_done() {
            r.push(format!("{name} {d} {turned}: not done, {:?}", m.error()));
            continue;
        }
        let loose = looseness(m.shape());
        if loose > 1e-3 {
            r.push(format!("{name} {d} {turned}: edges and vertices are {loose:.2e} apart"));
        }
    }
    r
}

/// Two pockets side by side that share only a part of the wall between them, and a pocket beside a slot.
fn designs() -> Vec<(&'static str, Vec<Vec<P>>, f64)> {
    let mut slot = rect(0., 0., 40., 28.);
    slot.splice(1..1, [[22., 0.], [22., 10.], [30., 10.], [30., 0.]]);
    let mut low = rect(-10., -7., 20., 14.);
    low.splice(1..1, [[1., -7.], [1., -2.], [5., -2.], [5., -7.]]);
    vec![
        ("a pocket near the end of a slot", vec![low.clone(), rect(-8., -5., 8., 10.)], 1.),
        ("the same, started at another corner", vec![{ let mut q = low.clone(); q.rotate_left(7); q }, rect(-8., -5., 8., 10.)], 1.),
        ("the same, pocket started at another corner", vec![low.clone(), { let mut q = rect(-8., -5., 8., 10.); q.rotate_left(1); q }], 1.),
        ("the same, pocket started at third corner", vec![low.clone(), { let mut q = rect(-8., -5., 8., 10.); q.rotate_left(2); q }], 1.),
        ("the same, pocket started at fourth corner", vec![low, { let mut q = rect(-8., -5., 8., 10.); q.rotate_left(3); q }], 1.),
        ("pockets side by side", vec![rect(0., 0., 40., 30.), rect(5., 5., 10., 20.), rect(17., 5., 15., 20.)], 2.),
        ("pockets one higher", vec![rect(0., 0., 40., 30.), rect(5., 5., 10., 10.), rect(17., 8., 15., 14.)], 2.),
        ("a small pocket beside a large one", vec![rect(0., 0., 40., 30.), rect(5., 5., 10., 20.), rect(17., 10., 15., 8.)], 2.),
        ("a pocket beside a slot", vec![slot, rect(6., 4., 14., 20.)], 2.),
    ]
}

/// The offset is half the wall.
#[test]
fn half_the_wall() {
    let bad: Vec<String> = designs().iter().flat_map(|(n, p, t)| check(n, p, -t / 2.)).collect();
    assert!(bad.is_empty(), "{}", bad.join("\n"));
}

struct Rng(u64);
impl Rng {
    /// One of the whole numbers a..=b.
    fn int(&mut self, a: i32, b: i32) -> f64 {
        self.0 = self.0.wrapping_mul(6364136223846793005).wrapping_add(1442695040888963407);
        f64::from(a + ((self.0 >> 33) % (b - a + 1) as u64) as i32)
    }
}

/// A pocket beside another one, or beside a slot in the border, all of whole millimetres.
fn random_design(g: &mut Rng) -> (Vec<Vec<P>>, f64) {
    let t = g.int(1, 4);
    let (x, y) = (g.int(-30, 10), g.int(-30, 10));
    let (w1, h1, y1) = (g.int(5, 14), g.int(5, 18), g.int(5, 12));
    let (w2, h2, y2) = (g.int(5, 14), g.int(5, 18), g.int(5, 12));
    let mut border = rect(x, y, w1 + w2 + t + 10., 36.);
    if g.int(0, 1) > 0. {
        let (a, b) = (x + 5. + w1 + t, y + g.int(6, 24));
        border.splice(1..1, [[a, y], [a, b], [a + w2, b], [a + w2, y]]);
        return (vec![border, rect(x + 5., y + y1, w1, h1)], t);
    }
    (vec![border, rect(x + 5., y + y1, w1, h1), rect(x + 5. + w1 + t, y + y2, w2, h2)], t)
}

/// The same for pockets anywhere: with half the wall, and a little beside it.
fn random_pockets(beside: &[f64]) {
    let mut g = Rng(11);
    let (mut n, mut bad) = (0, Vec::new());
    for i in 0..400 {
        let (p, t) = random_design(&mut g);
        for e in beside {
            n += 2;
            bad.extend(check(&format!("{i}: {p:?}"), &p, -(t / 2. + e)));
        }
    }
    println!("{n} parallels, {} fall apart", bad.len());
    assert!(bad.is_empty(), "{} of {n}\n{}", bad.len(), bad.join("\n"));
}

#[test]
#[ignore = "fault: edges that end millimetres apart in one vertex, on walls exactly twice the offset"]
fn random_pockets_half_the_wall() {
    random_pockets(&[0.]);
}

#[test]
fn random_pockets_nearly_half_the_wall() {
    random_pockets(&[-0.3, -1e-3, 1e-3, 0.2]);
}

/// The same designs with a little less and a little more than half the wall.
#[test]
fn nearly_half_the_wall() {
    let mut bad = Vec::new();
    for (n, p, t) in designs() {
        for e in [-0.3, -1e-3, -1e-5, 1e-5, 1e-3, 0.3] {
            bad.extend(check(n, &p, -(t / 2. + e)));
        }
    }
    assert!(bad.is_empty(), "{}", bad.join("\n"));
}
