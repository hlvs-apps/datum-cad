// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! BRepOffsetAPI_MakeOffset beside its results: several Performs on one object, what is left of a wire, errors, and
//! where the edges come from. The right answers are lengths of parallels by formula.

use occt_brepadaptor::BRepAdaptorCurve;
use occt_brepbuilder::make_wire::MakeWire;
use occt_brepbuilder::{MakeEdge, MakeVertex};
use occt_brepbuilder2::find_surface::make_face_wire;
use occt_brepfill::offset_ancestors::OffsetAncestors;
use occt_brepfill::offset_wire::OffsetWire;
use occt_gp::{Ax2, Circ, Dir, Elips, Pnt};
use occt_offset::api::MakeWireOffset;
use occt_offset::JoinType;
use occt_topo::{topods, Edge, Explorer, Face, Orientation, Shape, ShapeEnum, Vertex, Wire};
use std::f64::consts::PI;

fn wire(e: &[Edge]) -> Wire {
    MakeWire::from_edges(e).unwrap().wire().unwrap().clone()
}

fn polygon(p: &[(f64, f64, f64)], closed: bool) -> Wire {
    let v: Vec<Vertex> = p.iter().map(|p| MakeVertex::new(&Pnt::new(p.0, p.1, p.2))).collect();
    let n = if closed { v.len() } else { v.len() - 1 };
    let e: Vec<Edge> =
        (0..n).map(|i| MakeEdge::from_vertices(&v[i], &v[(i + 1) % v.len()]).unwrap().edge().unwrap().clone()).collect();
    wire(&e)
}

fn rectangle(a: f64, b: f64) -> Wire {
    polygon(&[(0., 0., 0.), (a, 0., 0.), (a, b, 0.), (0., b, 0.)], true)
}

fn face(w: &Wire) -> Face {
    make_face_wire(w, true).unwrap().1.unwrap()
}

/// The length of the edges, by Simpson's rule.
fn length(s: &Shape) -> f64 {
    const N: i32 = 200;
    let mut sum = 0.;
    for e in Explorer::find(s, ShapeEnum::Edge) {
        let c = BRepAdaptorCurve::new(&topods::edge(&e).unwrap()).unwrap();
        let (f, l) = (c.first_parameter(), c.last_parameter());
        for i in 0..=N {
            let speed = c.d1(f + (l - f) * f64::from(i) / f64::from(N)).unwrap().d1.magnitude();
            let weight = if i == 0 || i == N { 1. } else { 2. + 2. * f64::from(i % 2) };
            sum += speed * weight * (l - f) / f64::from(3 * N);
        }
    }
    sum
}

fn close(a: f64, b: f64) {
    assert!((a - b).abs() < 1e-6, "{a}, not {b}");
}

/// The senses of the edges in the wires of a shape.
fn senses(s: &Shape) -> Vec<Orientation> {
    Explorer::find(s, ShapeEnum::Wire).map(|w| w.orientation()).collect()
}

#[test]
fn one_object_many_distances() {
    let mut m = MakeWireOffset::from_face(&face(&rectangle(20., 10.)), JoinType::Arc, false);
    let round = |d: f64| 60. + 2. * PI * d;
    m.perform(1., 0.).unwrap();
    close(length(m.shape()), round(1.));
    let first = senses(m.shape());
    // The second time the wires are not turned again: OCCT forgets to turn the result back.
    m.perform(3., 0.).unwrap();
    close(length(m.shape()), round(3.));
    assert_eq!(senses(m.shape()), first);
    m.perform(-2., 0.).unwrap();
    close(length(m.shape()), 60. - 16.);
    // Nothing is left: a compound without wires.
    m.perform(-6., 0.).unwrap();
    assert!(m.is_done() && m.error().is_none());
    assert_eq!(Explorer::find(m.shape(), ShapeEnum::Wire).count(), 0);
    m.perform(-1., 2.5).unwrap();
    assert!(m.is_done());
    let z = occt_topo::brep::tool::pnt(&topods::vertex(Explorer::find(m.shape(), ShapeEnum::Vertex).current()).unwrap()).z();
    close(z, 2.5);
}

#[test]
fn a_dumbbell_falls_apart() {
    // Two squares of 10 with a bridge of 4 between them.
    let p = [(0., 0.), (10., 0.), (10., 3.), (20., 3.), (20., 0.), (30., 0.), (30., 10.), (20., 10.), (20., 7.), (10., 7.), (10., 10.), (0., 10.)];
    let p: Vec<_> = p.iter().map(|p| (p.0, p.1, 0.)).collect();
    let f = face(&polygon(&p, true));
    // Two squares of 4. With round corners, arcs about the corners of the bridge bulge into it.
    let bulge = 2. * 3. * (2_f64 / 3.).asin() - 4.;
    for (join, more) in [(JoinType::Arc, bulge), (JoinType::Intersection, 0.)] {
        let mut m = MakeWireOffset::from_face(&f, join, false);
        m.perform(-3., 0.).unwrap();
        assert!(m.is_done());
        assert_eq!(Explorer::find(m.shape(), ShapeEnum::Wire).count(), 2);
        close(length(m.shape()), 2. * (16. + more));
    }
}

#[test]
fn sharp_and_round_corners() {
    let w = rectangle(20., 10.);
    for (join, l) in [(JoinType::Arc, 60. + 4. * PI), (JoinType::Intersection, 60. + 16.)] {
        let mut m = MakeWireOffset::from_wire(&w, join, false);
        m.perform(2., 0.).unwrap();
        close(length(m.shape()), l);
    }
}

#[test]
fn an_open_wire_gets_a_parallel_all_round_or_on_one_side() {
    let w = polygon(&[(0., 0., 0.), (10., 0., 0.), (10., 8., 0.)], false);
    let mut m = MakeWireOffset::from_wire(&w, JoinType::Arc, false);
    m.perform(1., 0.).unwrap();
    // Round the ends and the salient corner; the re-entrant corner takes 1 from both edges.
    close(length(m.shape()), 2. * 18. - 2. + PI * 2. + PI / 2.);
    let mut m = MakeWireOffset::from_wire(&w, JoinType::Arc, true);
    m.perform(1., 0.).unwrap();
    let l = length(m.shape());
    assert!((l - 16.).abs() < 1e-6 || (l - 18. - PI / 2.).abs() < 1e-6, "{l}");
}

#[test]
fn an_ellipse_as_arcs() {
    let ax = Ax2::new(Pnt::new(1., 2., 0.), Dir::new(0., 0., 1.).unwrap(), Dir::new(1., 0., 0.).unwrap()).unwrap();
    let c = MakeEdge::ellipse(&Elips::new(ax, 20., 12.).unwrap());
    let w = wire(&[MakeEdge::curve(&c).unwrap().edge().unwrap().clone()]);
    let around = length(w.as_shape());
    for approx in [false, true] {
        let mut m = MakeWireOffset::from_wire(&w, JoinType::Arc, false);
        m.set_approx(approx);
        m.perform(3., 0.).unwrap();
        assert!(m.is_done(), "{:?}", m.error());
        // A smooth convex line grows by 2 pi times the distance.
        let l = length(m.shape()) - around;
        assert!((l - 6. * PI).abs() < if approx { 1e-2 } else { 1e-4 }, "approx {approx}: {l}");
    }
}

#[test]
fn where_edges_come_from() {
    let w = rectangle(20., 10.);
    let f = face(&w);
    let mut m = MakeWireOffset::from_face(&f, JoinType::Arc, false);
    m.perform(1., 0.).unwrap();
    let edges = Explorer::find(f.as_shape(), ShapeEnum::Edge);
    for e in edges {
        let g = m.generated(&e);
        assert_eq!(g.len(), 1);
        close(length(&g[0]), length(&e));
    }
    let v = Explorer::find(f.as_shape(), ShapeEnum::Vertex).current().clone();
    let g = m.generated(&v);
    close(length(&g[0]), PI / 2.);

    let mut o = OffsetWire::new(&f, occt_mat2d::JoinType::Arc, false).unwrap();
    o.perform(1., 0.).unwrap();
    let a = OffsetAncestors::of(&mut o);
    for x in Explorer::find(o.shape(), ShapeEnum::Edge) {
        let e = topods::edge(&x).unwrap();
        assert!(a.has_ancestor(&e));
        close(length(a.ancestor(&e).unwrap()), length(&x) + 2.);
    }
}

#[test]
fn wrong_input_is_an_error() {
    assert!(MakeWireOffset::new().perform(1., 0.).is_err());
    let twisted = polygon(&[(0., 0., 0.), (10., 0., 0.), (10., 10., 5.), (0., 10., 0.)], true);
    let mut m = MakeWireOffset::from_wire(&twisted, JoinType::Arc, false);
    m.perform(1., 0.).unwrap();
    assert!(!m.is_done() && m.shape().is_null() && m.error().is_some());
    // A circle that shrinks to nothing.
    let ax = Ax2::new(Pnt::default(), Dir::new(0., 0., 1.).unwrap(), Dir::new(1., 0., 0.).unwrap()).unwrap();
    let c = MakeEdge::circle(&Circ::new(ax, 5.).unwrap());
    let f = face(&wire(&[MakeEdge::curve(&c).unwrap().edge().unwrap().clone()]));
    let mut m = MakeWireOffset::from_face(&f, JoinType::Arc, false);
    m.perform(-4., 0.).unwrap();
    close(length(m.shape()), 2. * PI);
    // OCCT gives the shape of the Perform before and says done.
    m.perform(-5.5, 0.).unwrap();
    assert!(!m.is_done() && m.shape().is_null() && m.error().is_none());
}
