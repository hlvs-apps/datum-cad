// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//
// SPDX-License-Identifier: LGPL-2.1-only WITH OCCT-exception-1.0

//! Where fillets and chamfers do better than OCCT 8.0.2 (DEPARTURES.md). The right answers come from formulas.

use std::f64::consts::PI;
use std::sync::Arc;

use occt_brepbuilder::{MakeEdge, MakeFace, MakeWire};
use occt_check::Analyzer;
use occt_convert::conic::ParameterisationType;
use occt_convert::geom_convert::curve_to_bspline_curve;
use occt_fillet::{FilletShape, LocalOperation, MakeChamfer, MakeFillet};
use occt_geom::{Circle, Curve, HCurve, Line, Plane, Surface, TrimmedCurve};
use occt_gp::{Ax2, Ax3, Dir, Pnt, Vec3};
use occt_gprop::brep_gprop;
use occt_prim::api::MakeBox;
use occt_prim::prism::MakePrism;
use occt_topo::brep::tool;
use occt_topo::{top_exp, topods, Edge, IndexedMapOfShape, Shape, ShapeEnum};

fn volume(s: &Shape) -> f64 {
    brep_gprop::volume_properties(s, false, false).unwrap().mass()
}

fn is_sound(s: &Shape) -> bool {
    Analyzer::new(s, true).unwrap().is_valid(s).unwrap()
}

fn edges(s: &Shape) -> Vec<Edge> {
    let mut m = IndexedMapOfShape::new();
    top_exp::map_shapes(s, ShapeEnum::Edge, &mut m);
    m.iter().map(|e| topods::edge(e).unwrap()).collect()
}

/// A prism of height `h` over the face that these curves bound.
fn prism(outline: &[HCurve], h: f64) -> Shape {
    let mut w = MakeWire::new();
    for c in outline {
        w.add_edge(MakeEdge::curve(c).unwrap().edge().unwrap()).unwrap();
    }
    let ground = Ax3::new(Pnt::new(0.0, 0.0, 0.0), Dir::DZ, Dir::DX).unwrap();
    let f = MakeFace::surface_wire(&Arc::new(Surface::Plane(Plane::new(ground))), w.wire().unwrap(), true).unwrap();
    MakePrism::new(f.face_result().unwrap().as_shape(), &Vec3::new(0.0, 0.0, h), false, true).unwrap().shape
}

/// The part of a curve as a spline, so that its wall is a face like any other for the builder.
fn spline(c: Curve, from: f64, to: f64) -> HCurve {
    let part = TrimmedCurve::with_defaults(Arc::new(c), from, to).unwrap().into();
    Arc::new(Curve::BSpline(curve_to_bspline_curve(&part, ParameterisationType::QuasiAngular).unwrap()))
}

fn line(a: (f64, f64), b: (f64, f64)) -> HCurve {
    let (p, q) = (Pnt::new(a.0, a.1, 0.0), Pnt::new(b.0, b.1, 0.0));
    let d = Dir::from_vec(Vec3::from_points(&p, &q)).unwrap();
    spline(Line::from_pnt_dir(p, d).into(), 0.0, p.distance(&q))
}

/// An arc about `c` from the angle `a` to `b`, against the clock.
fn arc(c: (f64, f64), r: f64, a: f64, b: f64) -> HCurve {
    let at = Ax2::new(Pnt::new(c.0, c.1, 0.0), Dir::DZ, Dir::DX).unwrap();
    spline(Circle::new(at, r).unwrap().into(), a, b)
}

/// Chamfers with the distance `d` on both rims of a prism over an outline without corners. What they take away is the rim
/// times half the square of the distance, less what the bends save: `L d^2 / 2 - pi d^3 / 3` for each rim.
fn chamfered_rims(what: &str, outline: &[HCurve], area: f64, length: f64, h: f64, d: f64) {
    let s = prism(outline, h);
    assert!((volume(&s) - area * h).abs() < 1.0e-6 * area * h, "{what}: {} for {}", volume(&s), area * h);
    let mut m = MakeChamfer::new(&s);
    for e in edges(&s) {
        let (a, b) = top_exp::vertices(&e, false);
        if (tool::pnt(&a).z() - tool::pnt(&b).z()).abs() < 1.0e-6 && m.contour(&e) == 0 {
            m.add_dist(d, &e).unwrap();
        }
    }
    m.build().unwrap();
    assert!(m.is_done(), "{what}, {d}");
    let made = m.shape().unwrap();
    assert!(is_sound(&made), "{what}, {d}");
    let right = area * h - 2.0 * (length * d * d / 2.0 - PI * d.powi(3) / 3.0);
    let off = volume(&made) - right;
    // The surfaces may lie 1e-4 mm from their place.
    assert!(off.abs() < 1.0e-4 * 2.0 * length * d, "{what}, {d}: {off:e} mm3 off {right}");
}

/// Two straight sides and two half circles: the curvature of the outline jumps four times.
#[test]
fn a_chamfer_keeps_its_distance_where_a_line_meets_an_arc() {
    for (l, r) in [(20.0, 5.0), (3.0, 8.0), (60.0, 4.0)] {
        let x = l / 2.0;
        let outline = [
            line((-x, -r), (x, -r)),
            arc((x, 0.0), r, -PI / 2.0, PI / 2.0),
            line((x, r), (-x, r)),
            arc((-x, 0.0), r, PI / 2.0, 3.0 * PI / 2.0),
        ];
        for d in [0.3, 1.0, 2.0] {
            chamfered_rims(&format!("sides {l}, ends {r}"), &outline, 2.0 * l * r + PI * r * r, 2.0 * l + 2.0 * PI * r, 6.0, d);
        }
    }
}

/// A rectangle with four different rounded corners.
#[test]
fn a_chamfer_keeps_its_distance_round_corners_of_any_radius() {
    let (w, h) = (30.0, 20.0);
    let r = [2.5, 4.0, 6.0, 3.0];
    let outline = [
        line((r[0], 0.0), (w - r[1], 0.0)),
        arc((w - r[1], r[1]), r[1], -PI / 2.0, 0.0),
        line((w, r[1]), (w, h - r[2])),
        arc((w - r[2], h - r[2]), r[2], 0.0, PI / 2.0),
        line((w - r[2], h), (r[3], h)),
        arc((r[3], h - r[3]), r[3], PI / 2.0, PI),
        line((0.0, h - r[3]), (0.0, r[0])),
        arc((r[0], r[0]), r[0], PI, 3.0 * PI / 2.0),
    ];
    let area = w * h - (1.0 - PI / 4.0) * r.iter().map(|r| r * r).sum::<f64>();
    let length = 2.0 * (w + h) - (2.0 - PI / 2.0) * r.iter().sum::<f64>();
    for d in [0.4, 1.0, 1.8] {
        chamfered_rims("rounded rectangle", &outline, area, length, 8.0, d);
    }
}

/// A size that does not fit is refused, and the body that OCCT gives can still be looked at.
#[test]
fn a_size_that_does_not_fit_is_refused() {
    // The rounds of the upper and of the lower edges need 5 mm, and the box is 4 mm high.
    let s = MakeBox::new(10.0, 10.0, 4.0).solid().unwrap().as_shape().clone();
    let mut m = MakeFillet::new(&s, FilletShape::Rational);
    for e in edges(&s) {
        m.add_radius(2.5, &e).unwrap();
    }
    m.build().unwrap();
    assert!(!m.is_done());
    assert!(m.shape().is_err());
    assert!(!is_sound(m.damaged_shape().unwrap()));

    // At its sharp ends the ellipse has a radius of 0.28 mm, less than the chamfer.
    let at = Ax2::new(Pnt::new(0.0, 0.0, 0.0), Dir::DZ, Dir::DX).unwrap();
    let ellipse: HCurve = Arc::new(occt_geom::Ellipse::new(at, 5.5, 1.25).unwrap().into());
    let s = prism(&[ellipse], 15.0);
    let mut m = MakeChamfer::new(&s);
    for e in edges(&s) {
        m.add_dist(0.3, &e).unwrap();
    }
    m.build().unwrap();
    assert!(!m.is_done());
    assert!(m.damaged_shape().is_some());
}
