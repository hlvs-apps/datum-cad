// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! Rounded outlines whose area a formula knows, and corners that have to be refused.

use occt_brepbuilder::make_edge::MakeEdge;
use occt_brepbuilder::make_face::{plane, MakeFace};
use occt_brepbuilder::make_wire::MakeWire;
use occt_brepbuilder2::make_edge::MakeEdgeP;
use occt_check::Analyzer;
use occt_fillet2d::{ConstructionError as Status, MakeFillet2d};
use occt_geom::{BSplineCurve, Curve, HCurve};
use occt_gp::{Ax2, Circ, Dir, Pln, Pnt};
use occt_topo::top_exp;
use occt_topo::topods::{self, Edge, Face, Vertex};
use occt_topo::{IndexedMapOfShape, ShapeEnum};
use std::f64::consts::PI;
use std::sync::Arc;

fn at(x: f64, y: f64) -> Pnt {
    Pnt::new(x, y, 0.0)
}
fn line(a: Pnt, b: Pnt) -> Edge {
    MakeEdge::from_points(&a, &b).unwrap().edge().unwrap().clone()
}
fn curve(c: Curve, a: Pnt, b: Pnt) -> Edge {
    let c: HCurve = Arc::new(c);
    MakeEdgeP::curve_points(&c, &a, &b).unwrap().edge().unwrap().clone()
}
fn face(edges: &[Edge]) -> Face {
    let wire = MakeWire::from_edges(edges).unwrap();
    MakeFace::surface_wire(&plane(&Pln::default()), wire.wire().unwrap(), true)
        .unwrap()
        .face_result()
        .unwrap()
        .clone()
}
fn polygon(p: &[Pnt]) -> Face {
    face(
        &(0..p.len())
            .map(|i| line(p[i], p[(i + 1) % p.len()]))
            .collect::<Vec<_>>(),
    )
}
fn corners(f: &Face) -> Vec<Vertex> {
    let mut m = IndexedMapOfShape::new();
    top_exp::map_shapes(f, ShapeEnum::Vertex, &mut m);
    m.iter().map(|v| topods::vertex(v).unwrap()).collect()
}
fn area(f: &Face) -> f64 {
    let valid = Analyzer::new(f, true).unwrap().is_valid(f).unwrap();
    assert!(valid, "BRepCheck");
    occt_gprop::surface_properties(f, false).unwrap().mass()
}
/// Rounds the corners one after the other; the status of the last call and the face.
fn round(f: &Face, radius: f64) -> (Status, MakeFillet2d) {
    let mut m = MakeFillet2d::new(f).unwrap();
    assert_eq!(m.status(), Status::Ready);
    for v in corners(f) {
        m.add_fillet(&v, radius).unwrap();
        if m.status() != Status::IsDone {
            break;
        }
    }
    (m.status(), m)
}

#[test]
fn regular_polygons() {
    for n in 3..9 {
        let angle = PI / n as f64;
        let p: Vec<Pnt> = (0..n)
            .map(|i| {
                at(
                    5.0 * (2.0 * angle * i as f64).cos(),
                    5.0 * (2.0 * angle * i as f64).sin(),
                )
            })
            .collect();
        let full = n as f64 * 25.0 * angle.sin() * angle.cos();
        // Up to just below the radius of the inscribed circle, which leaves nothing of the edges.
        for r in [0.01, 0.5, 2.0, 5.0 * angle.cos() - 1e-3] {
            let (status, mut m) = round(&polygon(&p), r);
            assert_eq!(status, Status::IsDone, "{n} corners, radius {r}");
            let want = full - n as f64 * r * r * (angle.tan() - angle);
            let got = area(m.shape().unwrap());
            assert!((got - want).abs() < 1e-9, "{n} corners, radius {r}: {got}, not {want}");
            assert_eq!(m.nb_curves(), n);
        }
    }
}

#[test]
fn between_a_line_and_an_arc() {
    // The upper half of a circle of radius 5 over its diameter, with both corners rounded by 1.
    let circle =
        MakeEdge::circle(&Circ::new(Ax2::from_pnt_dir(at(0.0, 0.0), Dir::new(0.0, 0.0, 1.0).unwrap()), 5.0).unwrap());
    let arc = MakeEdgeP::curve_points(&circle, &at(5.0, 0.0), &at(-5.0, 0.0))
        .unwrap()
        .edge()
        .unwrap()
        .clone();
    let (status, mut m) = round(&face(&[line(at(-5.0, 0.0), at(5.0, 0.0)), arc]), 1.0);
    assert_eq!(status, Status::IsDone);
    // The fillets have their centres at height 1 and 4 from the middle. Beyond them lies what they cut away: the
    // sector of the big circle from the line to the point of contact, less the triangle under it and the fillet's own.
    let x = 15f64.sqrt();
    let a = (1.0 / x).atan();
    let cut = 0.5 * 25.0 * a - 0.5 * x * 1.0 - 0.5 * (PI / 2.0 + a);
    let got = area(m.shape().unwrap());
    let want = 12.5 * PI - 2.0 * cut;
    assert!((got - want).abs() < 1e-9, "{got}, not {want}");
}

#[test]
fn what_does_not_fit_is_refused() {
    let square = polygon(&[at(0.0, 0.0), at(10.0, 0.0), at(10.0, 10.0), at(0.0, 10.0)]);
    // One corner has room for a radius that two do not have.
    let mut m = MakeFillet2d::new(&square).unwrap();
    m.add_fillet(&corners(&square)[0], 6.0).unwrap();
    assert_eq!(m.status(), Status::IsDone);
    assert_eq!(round(&square, 6.0).0, Status::ComputationError);
    assert_eq!(round(&square, 11.0).0, Status::ComputationError);
    let (_, mut m) = round(&square, 11.0);
    assert!(m.shape().is_err());

    // A corner at a spline.
    let poles = vec![at(10.0, 0.0), at(8.0, 6.0), at(0.0, 6.0)];
    let spline = Curve::BSpline(BSplineCurve::new(poles, vec![0.0, 1.0], vec![3, 3], 2, false).unwrap());
    let f = face(&[
        line(at(0.0, 0.0), at(10.0, 0.0)),
        curve(spline, at(10.0, 0.0), at(0.0, 6.0)),
        line(at(0.0, 6.0), at(0.0, 0.0)),
    ]);
    let statuses: Vec<Status> = corners(&f)
        .iter()
        .map(|v| {
            let mut m = MakeFillet2d::new(&f).unwrap();
            m.add_fillet(v, 0.5).unwrap();
            m.status()
        })
        .collect();
    assert_eq!(statuses.iter().filter(|s| **s == Status::NotAuthorized).count(), 2);
    assert_eq!(statuses.iter().filter(|s| **s == Status::IsDone).count(), 1);

    // Two edges in line have no corner, and a vertex of another face is none of this one's.
    let f = polygon(&[at(0.0, 0.0), at(5.0, 0.0), at(10.0, 0.0), at(10.0, 10.0)]);
    let mut m = MakeFillet2d::new(&f).unwrap();
    let mid = corners(&f)
        .into_iter()
        .find(|v| occt_topo::brep::tool::pnt(v).x() == 5.0)
        .unwrap();
    m.add_fillet(&mid, 1.0).unwrap();
    assert_eq!(m.status(), Status::TangencyError);
    m.add_fillet(&corners(&square)[0], 1.0).unwrap();
    assert_eq!(m.status(), Status::ConnexionError);
}
