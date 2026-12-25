// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! Bodies of `oracle/heal_check.cpp`: random designs, cut into pieces, moved, mirrored, scaled and broken. What OCCT says of
//! them, and answers that need no kernel. The small classes are asked by `oracle/heal_units.cpp`.

mod ops;
mod units;

use std::collections::BTreeMap;
use std::sync::Arc;

use occt_geom::geom2d::BSplineCurve2d;
use occt_geom::{Circle, CylindricalSurface, Line, OffsetCurve, OffsetSurface, Plane};
use occt_gp::{Ax2, Ax3, Dir, Trsf};
use occt_shapeanalysis::prelude::*;
use occt_shapeanalysis::shape_analysis::{ShapeAnalysisEdge, ShapeAnalysisShell, ShapeAnalysisSurface, ShapeContents};
use occt_shapediff::read_text;
use occt_shapefix::{ShapeFixEdge, ShapeFixFace, ShapeFixWireVertex};
use occt_shapeupgrade::UnifySameDomain;
use occt_testkit::golden;

/// Runs the cases of a golden that `wanted` chooses, and tells which differ from OCCT.
fn replay(name: &str, asks_units: bool, wanted: impl Fn(&str, &str) -> bool) {
    let mut bodies = BTreeMap::new();
    let (mut nb, mut wrong) = (0, vec![]);
    let cases = golden(name);
    for c in &cases {
        let text = |k: &str| c[k].as_str().unwrap();
        if !c["body"].is_null() {
            bodies.insert(text("body"), text("text"));
            continue;
        }
        let (op, on) = (text("op"), text("on"));
        if !wanted(op, on) {
            continue;
        }
        nb += 1;
        let s = read_text(bodies[on]).unwrap();
        let mut said = String::new();
        let differs = if asks_units {
            let made = units::run(op, &s, on, &mut said);
            let shape = match (text("out"), made) {
                ("", _) => None,
                (want, Some(m)) => Some(ops::judge(want, "", "", &Ok(m))).filter(|v| !v.starts_with("same")),
                _ => Some("no shape".into()),
            };
            first_far(text("says"), &said).or(shape)
        } else {
            let got = ops::run(op, &s, &mut said).map_err(|e| format!("threw {e}"));
            Some(ops::judge(text("out"), text("says").trim(), said.trim(), &got)).filter(|v| !v.starts_with("same") || v.contains("SAYS"))
        };
        if let Some(d) = differs {
            wrong.push(format!("{op} {on}: {d}"));
        }
    }
    assert!(nb > 0 && wrong.is_empty(), "{} of {nb} differ:\n{}", wrong.len(), wrong.join("\n"));
}

/// The first word of two answers that differs by more than 1e-9 of its size.
fn first_far(want: &str, got: &str) -> Option<String> {
    let split = |s: &str| s.trim().split(['[', ']', ',', ' ', '\n']).filter(|w| !w.is_empty()).map(String::from).collect::<Vec<_>>();
    let (a, b) = (split(want), split(got));
    for (i, (x, y)) in a.iter().zip(&b).enumerate() {
        let near = || {
            let (u, v) = (x.parse::<f64>().ok()?, y.parse::<f64>().ok()?);
            Some((u - v).abs() <= 1e-9 * u.abs().max(1e-3))
        };
        if x != y && near() != Some(true) {
            return Some(format!("after {:?} occt {x} port {y}", &a[i.saturating_sub(4)..i]));
        }
    }
    (a.len() != b.len()).then(|| format!("{} words, OCCT {}", b.len(), a.len()))
}

/// A body of a golden.
fn body(golden_name: &str, name: &str) -> Shape {
    let cases = golden(golden_name);
    let c = cases.iter().find(|c| c["body"] == name).unwrap();
    read_text(c["text"].as_str().unwrap()).unwrap()
}

const FAULTS: &str = "heal_check_faults";

#[test]
fn random_designs() {
    replay("heal_check", false, |_, _| true);
}

#[test]
fn small_classes() {
    replay("heal_check_units", true, |_, _| true);
}

#[test]
#[ignore = "needs OCCT_GOLDENS"]
fn many_random_designs() {
    replay("heal_check_many", false, |_, _| true);
}

/// ShapeFix_Edge::FixReversed2d finds the pcurve of an edge that has a place of its own.
#[test]
fn reversed_pcurves_of_placed_bodies() {
    replay(FAULTS, false, |_, on| on.ends_with("_placed_smooth"));
}

/// BRepLib::SameParameter of pcurves that are only C0.
#[test]
fn pcurves_with_kinks_at_another_speed() {
    replay(FAULTS, false, |_, on| on.ends_with("_speed"));
}

#[test]
fn unify_across_offset_curves() {
    replay(FAULTS, false, |_, on| on.ends_with("_offset_curves"));
}

/// Canonical forms where the centre of an ellipse is far away, a half cone whose wire runs the wrong way, offset curves on a
/// mirrored plane, and a range that runs backwards.
#[test]
fn degenerate_and_mirrored_bodies() {
    replay("heal_check_repairs", false, |_, _| true);
}

#[test]
fn bare_face_on_an_offset_surface() {
    replay(FAULTS, false, |_, on| on.ends_with("_bare"));
}

#[test]
fn unify_with_an_edge_without_length() {
    replay(FAULTS, false, |op, on| op == "unify" && on.ends_with("_numbers"));
}

#[test]
fn a_curve_range_far_out() {
    replay(FAULTS, false, |op, _| op == "projaux");
}

/// OCCT crashes on this body. Here it is an answer or an error.
#[test]
fn tails_of_a_wire_with_doubled_edges() {
    let _ = ops::run("shape_all", &body(FAULTS, "solids5_small_twice"), &mut String::new());
}

/// Two cylinders with opposite axes, end to end, become one. The pcurves of both fit their edges.
#[test]
fn cylinders_with_opposite_axes() {
    let s = body("heal_check_repairs", "other_axes18_here_sound");
    let mut u = UnifySameDomain::from_shape(s, true, true, false);
    u.build().unwrap();
    assert_eq!(Explorer::find(u.shape(), ShapeEnum::Face).count(), 3);
    for v in Explorer::find(u.shape(), ShapeEnum::Vertex) {
        assert!(tol_of(&as_v(&v)).unwrap() < 1e-6);
    }
    let volume = occt_gprop::brep_gprop::volume_properties(u.shape(), false, false).unwrap().mass();
    assert!((volume - 1271.921872156551).abs() < 1e-8, "{volume}");
}

/// Vertices as large as their faces: the faces are cut at them without end. OCCT crashes, here it is an error.
#[test]
fn faces_that_are_cut_without_end() {
    assert!(ops::run("splitfaces", &body("heal_check_repairs", "ribs3_mirrored_swallow"), &mut String::new()).is_err());
}

// ---- answers without a kernel ----

fn at(x: f64, y: f64, z: f64) -> Trsf {
    let mut t = Trsf::new();
    t.set_translation(&Vec3::new(x, y, z));
    t
}
fn moved(s: &Shape, x: f64, y: f64, z: f64) -> Shape {
    s.moved(&Location::new(&at(x, y, z)))
}
/// An edge with vertices at its ends.
fn edge_on(c: Curve, a: f64, b: f64) -> Edge {
    let e = Builder.make_edge(Some(Arc::new(c.clone())), CONFUSION);
    for (t, o) in [(a, Orientation::Forward), (b, Orientation::Reversed)] {
        Builder.add(&e, &Builder.make_vertex(&c.value(t).unwrap(), CONFUSION).oriented(o)).unwrap();
    }
    Builder.range(&e, a, b, false).unwrap();
    e
}
fn cylinder(r: f64) -> HSurface {
    Arc::new(Surface::Cylinder(CylindricalSurface::new(Ax3::from_pnt_dir(Pnt::new(0., 0., 0.), Dir::DZ), r).unwrap()))
}
fn arc(r: f64, a: f64, b: f64) -> Edge {
    let ax = Ax2::new(Pnt::new(0., 0., 0.), Dir::DZ, Dir::DX).unwrap();
    edge_on(Curve::Circle(Circle::new(ax, r).unwrap()), a, b)
}
/// A straight pcurve from one point to another over a range of its own.
fn straight(p: Pnt2d, q: Pnt2d, a: f64, b: f64) -> HCurve2d {
    Arc::new(Curve2d::BSpline(BSplineCurve2d::new(vec![p, q], vec![a, b], vec![2, 2], 1, false).unwrap()))
}

/// An arc on a cylinder whose pcurve is the same arc over 0..5 instead of 0..1. The curves lie on each other.
#[test]
fn deviation_of_a_pcurve_over_another_range() {
    let (e, f) = (arc(5., 0., 1.), Builder.make_face_loc(Some(cylinder(5.)), &Location::default(), CONFUSION));
    // at another speed: slow at first, quick at the end
    let p = vec![Pnt2d::new(0., 0.), Pnt2d::new(0.1, 0.), Pnt2d::new(1., 0.)];
    let c = Arc::new(Curve2d::BSpline(BSplineCurve2d::new(p, vec![0., 5.], vec![3, 3], 2, false).unwrap()));
    Builder.update_edge_pcurve_face(&e, Some(c), &f, CONFUSION).unwrap();
    Builder.range_face(&e, &f, 0., 5.).unwrap();
    Builder.same_range(&e, false).unwrap();
    Builder.same_parameter(&e, false).unwrap();
    let mut q = ShapeAnalysisEdge::new();
    let (_, deviation) = q.check_same_parameter(&e, 23).unwrap();
    assert!(deviation < 1e-5, "{deviation}");
}

/// A pcurve that runs against its curve, on a face and an edge that were moved together.
#[test]
fn a_reversed_pcurve_turns_also_after_a_move() {
    for by in [0., 30.] {
        let (e, f) = (arc(5., 0., 1.), Builder.make_face_loc(Some(cylinder(5.)), &Location::default(), CONFUSION));
        Builder.update_edge_pcurve_face(&e, Some(straight(Pnt2d::new(1., 0.), Pnt2d::new(0., 0.), 0., 1.)), &f, CONFUSION).unwrap();
        let place = if by == 0. { Location::default() } else { Location::new(&at(by, 0., 0.)) };
        let (e, f) = (as_e(&e.moved(&place)), as_f(&f.moved(&place)));
        assert!(ShapeFixEdge::new().fix_reversed_2d_face(&e, &f).unwrap());
        let (c, a, _) = pcurve(&e, &f);
        let u = c.unwrap().value(a).unwrap().x();
        assert!(u.abs() < 1e-9, "moved by {by}: the pcurve begins at {u}");
    }
}

#[test]
fn moved_edges_overlap() {
    let line = |z: f64| edge_on(Curve::Line(Line::from_pnt_dir(Pnt::new(0., 0., z), Dir::DX)), 0., 10.);
    let up = as_e(&moved(&line(0.), 0., 0., 5.));
    let mut tol = 1e-3;
    assert!(ShapeAnalysisEdge::new().check_overlapping(&line(5.), &line(5.), &mut tol, 0.).unwrap());
    assert!(ShapeAnalysisEdge::new().check_overlapping(&line(5.), &up, &mut tol, 0.).unwrap());
}

/// A plane face within four edges.
fn plane_face(edges: [Edge; 4]) -> Face {
    let f = Builder.make_face_loc(Some(Arc::new(Surface::Plane(Plane::from_pnt_dir(Pnt::new(0., 0., 0.), Dir::DZ)))), &Location::default(), CONFUSION);
    let w = Builder.make_wire();
    for e in edges {
        Builder.add(&w, &e).unwrap();
    }
    Builder.add(&f, &w).unwrap();
    f
}

/// ShapeContents counts the same in a body and in the body moved.
#[test]
fn contents_of_a_moved_body() {
    let e = arc(5., 0., 1.);
    let f = Builder.make_face_loc(Some(cylinder(5.)), &Location::default(), CONFUSION);
    Builder.update_edge_pcurve_face(&e, Some(straight(Pnt2d::new(0., 0.), Pnt2d::new(1., 0.), 0., 1.)), &f, CONFUSION).unwrap();
    let w = Builder.make_wire();
    Builder.add(&w, &e).unwrap();
    Builder.add(&f, &w).unwrap();
    let mut c = ShapeContents::new();
    c.perform(&f);
    assert_eq!(c.nb_no_pcurve, 0);
    c.perform(&moved(&f, 1., 2., 3.));
    assert_eq!(c.nb_no_pcurve, 0, "after a move");
}

/// Two faces on one side of an edge that both run the same way: the shell is badly oriented, asked once or twice.
#[test]
fn bad_shell_is_told_twice() {
    let line = |a: [f64; 2], b: [f64; 2]| {
        let (p, q) = (Pnt::new(a[0], a[1], 0.), Pnt::new(b[0], b[1], 0.));
        edge_on(Curve::Line(Line::from_pnt_dir(p, Dir::from_vec(Vec3::from_points(&p, &q)).unwrap())), 0., p.distance(&q))
    };
    let shared = line([1., 0.], [1., 1.]);
    let left = plane_face([line([0., 0.], [1., 0.]), shared.clone(), line([1., 1.], [0., 1.]), line([0., 1.], [0., 0.])]);
    let right = plane_face([line([2., 0.], [1., 0.]), shared, line([1., 1.], [2., 1.]), line([2., 1.], [2., 0.])]);
    let shell = Builder.make_shell();
    Builder.add(&shell, &left).unwrap();
    Builder.add(&shell, &right).unwrap();
    let mut q = ShapeAnalysisShell::new();
    assert!(q.check_oriented_shells(&shell, true, false));
    assert!(q.has_bad_edges());
    assert!(q.check_oriented_shells(&shell, true, false), "asked again");
}

/// Two half discs in one plane, their outer arcs circles or offsets of smaller circles: one disc.
#[test]
fn half_discs_become_a_disc() {
    use std::f64::consts::PI;
    for as_offset in [false, true] {
        let ax = Ax2::new(Pnt::new(0., 0., 0.), Dir::DZ, Dir::DX).unwrap();
        let circle = |r: f64| Curve::Circle(Circle::new(ax, r).unwrap());
        let round = || if as_offset { Curve::Offset(OffsetCurve::new(Arc::new(circle(6.)), -1., Dir::DZ, false).unwrap()) } else { circle(5.) };
        assert!(round().value(0.).unwrap().distance(&Pnt::new(5., 0., 0.)) < 1e-12);
        let (p, q) = (Builder.make_vertex(&Pnt::new(5., 0., 0.), CONFUSION), Builder.make_vertex(&Pnt::new(-5., 0., 0.), CONFUSION));
        let join = |c: Curve, a: f64, b: f64, from: &Vertex, to: &Vertex| {
            let e = Builder.make_edge(Some(Arc::new(c)), CONFUSION);
            Builder.add(&e, &from.oriented(Orientation::Forward)).unwrap();
            Builder.add(&e, &to.oriented(Orientation::Reversed)).unwrap();
            Builder.range(&e, a, b, false).unwrap();
            e
        };
        let side = join(Curve::Line(Line::from_pnt_dir(Pnt::new(5., 0., 0.), Dir::new(-1., 0., 0.).unwrap())), 0., 10., &p, &q);
        let (upper, lower) = (join(round(), 0., PI, &p, &q), join(round(), PI, 2. * PI, &q, &p));
        let face = |es: [Shape; 2]| {
            let f = Builder.make_face_loc(Some(Arc::new(Surface::Plane(Plane::from_pnt_dir(Pnt::new(0., 0., 0.), Dir::DZ)))), &Location::default(), CONFUSION);
            let w = Builder.make_wire();
            es.iter().for_each(|e| Builder.add(&w, e).unwrap());
            Builder.add(&f, &w).unwrap();
            f
        };
        let shell = Builder.make_shell();
        Builder.add(&shell, &face([upper.as_shape().clone(), as_e(&side.reversed()).as_shape().clone()])).unwrap();
        Builder.add(&shell, &face([side.as_shape().clone(), lower.as_shape().clone()])).unwrap();
        let mut u = UnifySameDomain::from_shape(shell.as_shape().clone(), true, true, false);
        u.build().unwrap();
        let count = |k| Explorer::find(u.shape(), k).count();
        assert_eq!(count(ShapeEnum::Face), 1, "offset curve: {as_offset}");
        assert_eq!((count(ShapeEnum::Wire), count(ShapeEnum::Edge) > 0), (1, true), "the rim is lost, offset curve: {as_offset}");
    }
}

/// A face on a whole ball, given as the offset of a smaller one, gets its natural bounds.
#[test]
fn natural_bounds_on_an_offset_surface() {
    let s = Surface::Offset(OffsetSurface::new(Arc::new(Surface::Sphere(occt_geom::SphericalSurface::new(Ax3::from_pnt_dir(Pnt::new(0., 0., 0.), Dir::DZ), 4.).unwrap())), 1., false).unwrap());
    let f = Builder.make_face_loc(Some(Arc::new(s)), &Location::default(), CONFUSION);
    let mut q = ShapeFixFace::from_face(&f).unwrap();
    q.perform().unwrap();
    assert!(Explorer::find(q.result(), ShapeEnum::Edge).count() > 0);
}

/// A wire that takes an edge there and back, as every face with a seam has one: its ends are put together.
#[test]
fn ends_of_a_wire_with_a_seam() {
    let e = edge_on(Curve::Line(Line::from_pnt_dir(Pnt::new(0., 0., 0.), Dir::DX)), 0., 10.);
    let w = Builder.make_wire();
    Builder.add(&w, &e).unwrap();
    Builder.add(&w, &e.reversed()).unwrap();
    let mut q = ShapeFixWireVertex::new();
    q.init_wire(&w, 1e-3).unwrap();
    q.fix().unwrap();
}

/// Geom2dConvert::C0BSplineToC1BSplineCurve with a tolerance larger than the curve: an answer or an error. OCCT divides
/// by zero here too, and dies.
#[test]
fn smoothing_with_a_tolerance_larger_than_the_curve() {
    let poles = vec![Pnt2d::new(0., 0.), Pnt2d::new(0.1, 0.), Pnt2d::new(0.2, 0.)];
    let c = BSplineCurve2d::new(poles, vec![1., 2., 3.], vec![2, 1, 2], 1, false).unwrap();
    assert!(occt_convert::concat::c0_bspline_to_c1(&c, 1e-7).is_ok());
    let _ = occt_convert::concat::c0_bspline_to_c1(&c, 2.);
}

/// Half a cone whose wire has the face on its right. The pcurves are closed over the tip, and the area is half of that of the
/// cone.
#[test]
fn half_a_cone_whose_wire_runs_the_wrong_way() {
    use std::f64::consts::PI;
    let (h, r) = (4., 3.);
    let slant = 5.;
    let cone = occt_geom::ConicalSurface::new(Ax3::from_pnt_dir(Pnt::new(0., 0., 0.), Dir::DZ), (r / h as f64).atan(), 0.).unwrap();
    let vertex = |p: Pnt| Builder.make_vertex(&p, CONFUSION);
    let (tip, p, q) = (vertex(Pnt::new(0., 0., 0.)), vertex(Pnt::new(r, 0., h)), vertex(Pnt::new(-r, 0., h)));
    let join = |c: Curve, b: f64, from: &Vertex, to: &Vertex| {
        let e = Builder.make_edge(Some(Arc::new(c)), CONFUSION);
        Builder.add(&e, &from.oriented(Orientation::Forward)).unwrap();
        Builder.add(&e, &to.oriented(Orientation::Reversed)).unwrap();
        Builder.range(&e, 0., b, false).unwrap();
        e
    };
    let side = |x: f64| Curve::Line(Line::from_pnt_dir(Pnt::new(0., 0., 0.), Dir::new(x, 0., h).unwrap()));
    let rim = Curve::Circle(Circle::new(Ax2::new(Pnt::new(0., 0., h), Dir::DZ, Dir::DX).unwrap(), r).unwrap());
    let f = Builder.make_face_loc(Some(Arc::new(Surface::Cone(cone))), &Location::default(), CONFUSION);
    let w = Builder.make_wire();
    Builder.add(&w, &join(side(r), slant, &tip, &p)).unwrap();
    Builder.add(&w, &join(rim, PI, &p, &q)).unwrap();
    Builder.add(&w, &join(side(-r), slant, &tip, &q).reversed()).unwrap();
    Builder.add(&f, &w).unwrap();
    let mut fix = ShapeFixFace::from_face(&f).unwrap();
    fix.perform().unwrap();
    let area = occt_gprop::brep_gprop::surface_properties(fix.result(), false).unwrap().mass();
    assert!((area.abs() - PI * r * slant / 2.).abs() < 1e-6, "{area}");
}

/// Points of a ball that is given as the offset of a smaller one: the latitude stays between the poles.
#[test]
fn parameters_on_the_offset_of_a_ball() {
    use std::f64::consts::PI;
    let ball = Surface::Sphere(occt_geom::SphericalSurface::new(Ax3::from_pnt_dir(Pnt::new(0., 0., 0.), Dir::DZ), 4.).unwrap());
    let s: HSurface = Arc::new(Surface::Offset(OffsetSurface::new(Arc::new(ball), 1., false).unwrap()));
    let mut q = ShapeAnalysisSurface::new(s).unwrap();
    for (u, v) in [(0.3f64, -0.2f64), (2., 1.), (4., -1.3), (6., 0.)] {
        let p = Pnt::new(5. * u.cos() * v.cos(), 5. * u.sin() * v.cos(), 5. * v.sin());
        let at = q.value_of_uv(p, 1e-7).unwrap();
        assert!(at.y().abs() <= PI / 2. && (at.y() - v).abs() < 1e-7 && (at.x() - u).abs() < 1e-7, "({u}, {v}): {at:?}");
    }
}

/// A ring of a cylinder between two circles, without a seam, and nobody gave a context: the result has the seam.
#[test]
fn a_seam_without_a_context() {
    use std::f64::consts::PI;
    let f = Builder.make_face_loc(Some(cylinder(5.)), &Location::default(), CONFUSION);
    for (z, o) in [(0., Orientation::Forward), (3., Orientation::Reversed)] {
        let ax = Ax2::new(Pnt::new(0., 0., z), Dir::DZ, Dir::DX).unwrap();
        let v = Builder.make_vertex(&Pnt::new(5., 0., z), CONFUSION);
        let e = Builder.make_edge(Some(Arc::new(Curve::Circle(Circle::new(ax, 5.).unwrap()))), CONFUSION);
        Builder.add(&e, &v.oriented(Orientation::Forward)).unwrap();
        Builder.add(&e, &v.oriented(Orientation::Reversed)).unwrap();
        Builder.range(&e, 0., 2. * PI, false).unwrap();
        let w = Builder.make_wire();
        Builder.add(&w, &e.oriented(o)).unwrap();
        Builder.add(&f, &w).unwrap();
    }
    let mut fix = ShapeFixFace::from_face(&f).unwrap();
    fix.perform().unwrap();
    let count = |k| Explorer::find(fix.result(), k).count();
    assert_eq!((count(ShapeEnum::Wire), count(ShapeEnum::Edge)), (1, 4));
    let area = occt_gprop::brep_gprop::surface_properties(fix.result(), false).unwrap().mass();
    assert!((area - 30. * PI).abs() < 1e-6, "{area}");
}
