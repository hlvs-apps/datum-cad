// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//
// SPDX-License-Identifier: LGPL-2.1-only WITH OCCT-exception-1.0

//! Where fillets and chamfers do better than OCCT 8.0.2 (DEPARTURES.md). The right answers come from formulas.

use std::f64::consts::PI;
use std::sync::Arc;

use occt_brepbuilder::{MakeEdge, MakeFace, MakeWire};
use occt_brepbuilder2::modifier::nurbs_convert::NurbsConvert;
use occt_check::Analyzer;
use occt_convert::conic::ParameterisationType;
use occt_convert::geom_convert::curve_to_bspline_curve;
use occt_fillet::{FilletShape, LocalOperation, MakeChamfer, MakeFillet};
use occt_geom::{Circle, Curve, HCurve, Line, Plane, Surface, TrimmedCurve};
use occt_gp::{Ax2, Ax3, Dir, Pnt, Vec3};
use occt_gprop::brep_gprop;
use occt_bop::Cut;
use occt_prim::api::{MakeBox, MakeOneAxis};
use occt_prim::prism::MakePrism;
use occt_topo::brep::tool;
use occt_topo::{top_exp, topods, Edge, IndexedMapOfShape, Shape, ShapeEnum};

/// With a bound for the error: the plain sum is 1e-5 off beside faces that are splines with many knots.
fn volume(s: &Shape) -> f64 {
    brep_gprop::volume_properties_eps(s, 1.0e-9, false, false).unwrap().0.mass()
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

/// Chamfers of 0.5 mm on the three edges at a corner of a prism whose walls meet at 135 degrees there. The corner between
/// them is a plane with four sides, one of them on the upper face, which is a spline like all others.
#[test]
fn three_chamfers_meet_on_a_spline_face() {
    let corners = [(0.0, 0.0), (13.0, 0.0), (13.0, 12.0), (12.0, 13.0), (0.0, 13.0)];
    let outline: Vec<HCurve> = (0..5).map(|i| line(corners[i], corners[(i + 1) % 5])).collect();
    let (h, d) = (9.0, 0.5);
    let s = NurbsConvert::new(&prism(&outline, h)).unwrap().shape().clone();
    let before = volume(&s);
    assert!((before - 168.5 * h).abs() < 1.0e-9 * before, "{before}");
    let mut m = MakeChamfer::new(&s);
    let at = Pnt::new(13.0, 12.0, h);
    let mut length = [0.0; 2];
    for e in edges(&s) {
        let (a, b) = top_exp::vertices(&e, false);
        let (a, b) = (tool::pnt(&a), tool::pnt(&b));
        if a.distance(&at) < 1.0e-6 || b.distance(&at) < 1.0e-6 {
            m.add_dist(d, &e).unwrap();
            length[usize::from((a.z() - b.z()).abs() > 1.0)] += a.distance(&b);
        }
    }
    m.build().unwrap();
    assert!(m.is_done());
    let made = m.shape().unwrap();
    assert!(is_sound(&made));
    // Triangles with two sides `d` along the edges, but for the corners, where the chamfers meet and end.
    let right = before - d * d / 2.0 * (length[0] + length[1] * (PI / 4.0).sin());
    assert!((volume(&made) - right).abs() < d.powi(3), "{} instead of {right}", volume(&made));
}

/// Chamfers by two distances at the sharp edge between a plane and a cone, whose walls meet at 53 degrees there: on a
/// frustum, and round a hole of that shape. Where the distance on one face reaches further in than the one on the other face,
/// the chamfer leans the other way, and between that it is a cylinder. The section is a triangle, and what it takes away is
/// its area times the way of its centre.
#[test]
fn a_chamfer_by_two_distances_beside_a_cone() {
    let at = Ax2::new(Pnt::new(0.0, 0.0, 0.0), Dir::DZ, Dir::DX).unwrap();
    // Radii 9 and 6, 4 high: the wall is 5 mm long.
    let frustum = MakeOneAxis::cone_axes(at, 9.0, 6.0, 4.0).unwrap().solid().unwrap().as_shape().clone();
    let hollow = {
        let block = MakeOneAxis::cylinder_axes(at, 14.0, 4.0).solid().unwrap().as_shape().clone();
        let hole = MakeOneAxis::cone_axes(at, 6.0, 9.0, 4.0).unwrap().solid().unwrap().as_shape().clone();
        Cut::new(block, hole).shape().clone()
    };
    let mut bad = vec![];
    for (what, s, r, inward) in [("frustum", &frustum, 9.0, -1.0), ("hole", &hollow, 6.0, 1.0)] {
        let mut faces = IndexedMapOfShape::new();
        top_exp::map_shapes(s, ShapeEnum::Face, &mut faces);
        let ground = |f: &occt_topo::Face| {
            occt_gprop::brep_gprop::surface_properties(f, false).is_ok_and(|p| p.centre_of_mass().z().abs() < 1.0e-9)
        };
        let edge = edges(s)
            .into_iter()
            .find(|e| {
                let (a, b) = top_exp::vertices(e, false);
                [a, b].iter().map(tool::pnt).all(|p| p.z().abs() < 1.0e-9 && (p.x().hypot(p.y()) - r).abs() < 1.0e-9)
            })
            .unwrap();
        let beside: Vec<occt_topo::Face> = faces
            .iter()
            .map(|f| topods::face(f).unwrap())
            .filter(|f| {
                let mut es = IndexedMapOfShape::new();
                top_exp::map_shapes(f, ShapeEnum::Edge, &mut es);
                es.iter().any(|e| e.is_same(&edge))
            })
            .collect();
        assert_eq!(beside.len(), 2, "{what}");
        for face in &beside {
            // The distances on the ground and along the wall: the wall reaches 0.6 of its distance over the ground.
            for (flat, slant) in [(1.0, 1.0), (2.0, 1.0), (1.0, 2.0), (0.5999, 1.0), (0.6, 1.0), (0.6001, 1.0), (1.2, 2.0), (0.4, 2.0), (0.8, 4.0), (3.0, 0.5), (0.6, 0.3)] {
                let (d1, d2) = if ground(face) { (flat, slant) } else { (slant, flat) };
                let mut m = MakeChamfer::new(s);
                m.add_dists(d1, d2, &edge, face).unwrap();
                m.build().unwrap();
                // The triangle lies on the side of the material.
                let centre = r + inward * (flat + 0.6 * slant) / 3.0;
                let right = volume(s) - 0.5 * flat * slant * 0.8 * 2.0 * PI * centre;
                let made = m.shape().ok().filter(is_sound).map(|made| volume(&made));
                if made.is_none_or(|v| (v - right).abs() > 1.0e-6) {
                    bad.push(format!("{what}, {flat} on the ground, {slant} on the wall, first {}: {made:?}, not {right}", if ground(face) { "ground" } else { "wall" }));
                }
            }
        }
    }
    assert!(bad.is_empty(), "{}", bad.join("\n"));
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
