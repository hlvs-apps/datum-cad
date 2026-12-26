// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! Bodies of `oracle/heal_check2.cpp`: faces whose wires cross seams and pass poles, designs joined from mirrored and turned
//! halves, and files with wires that run the wrong way. Their areas and volumes come from an integral over the parameters or
//! from the formula of the design.

mod ops;

use std::f64::consts::PI;
use std::sync::Arc;

use occt_geom::geom2d::BSplineCurve2d;
use occt_geom::{Circle, Line, SphericalSurface, ToroidalSurface};
use occt_gp::{Ax2, Ax3, Dir};
use occt_shapeanalysis::prelude::*;
use occt_shapediff::read_text;
use occt_shapefix::{ShapeFixEdge, ShapeFixWire};
use occt_testkit::golden;

fn replay(name: &str) {
    ops::replay(&golden(name), |_, _| true);
}

#[test]
fn more_random_designs() {
    replay("heal_check2");
}

#[test]
#[ignore = "needs OCCT_GOLDENS"]
fn many_more_random_designs() {
    // Two caps of cones, each as large as the other. OCCT leaves both inside out, the port one of them.
    const HALF_TURNED: (&str, &str) = ("process-step", "tips12_nested_steplike_turned");
    ops::replay(&golden("heal_check2_many"), |op, on| (op, on) != HALF_TURNED);
}

/// A body of the faults after an operation.
fn after(op: &str, name: &str) -> Shape {
    after_in("heal_check2_faults", op, name)
}
fn after_in(golden_name: &str, op: &str, name: &str) -> Shape {
    let cases = golden(golden_name);
    let c = cases.iter().find(|c| c["body"] == name).unwrap();
    ops::run(op, &read_text(c["text"].as_str().unwrap()).unwrap(), &mut String::new()).unwrap()
}
fn volume_is(s: &Shape, right: f64) {
    let v = occt_gprop::brep_gprop::volume_properties(s, false, false).unwrap().mass();
    assert!((v - right).abs() < 1e-5 * right, "volume {v}, right is {right}");
}
fn area_is(s: &Shape, right: f64) {
    let a = occt_gprop::brep_gprop::surface_properties(s, false).unwrap().mass();
    assert!((a - right).abs() < 1e-4 * right, "area {a}, right is {right}");
}

/// Half a plate with bosses, joined with its mirror image: valid, and OCCT makes the same valid body of fewer faces.
#[test]
fn mirrored_halves_keep_their_volume() {
    volume_is(&after("unify", "halves8_small_sound"), 0.0071058150979997174);
}

/// A nut with chamfered corners from two mirrored halves.
#[test]
fn a_mirrored_nut_keeps_its_volume() {
    volume_is(&after("unify", "nut2035_far_sound"), 530.5174136615873);
}

/// The two rims of a ring on a torus, or on the offset of one, in a single wire: an edge that is no isoline ties them and is
/// run there and back.
#[test]
fn a_slanted_seam_on_a_torus() {
    area_is(&after("process-step", "ring-torus-015_here_bridge"), 86.94250463673774);
    area_is(&after("process-step", "ring-offset-147_tiny_bridge"), 0.0004545174926532112);
}

/// Two wedges of a ball that meet at its pole, in one wire: not the rest of the ball.
#[test]
fn two_wedges_that_meet_at_a_pole() {
    area_is(&after("process-step", "pole-ball-pair-bare-0158_placed_sound"), 38.36858420672125);
    area_is(&after("process-step", "pole-ball-pair-nodeg-25054_far_sound"), 80.0414728613256);
}

/// The same on a turned spline. The area is right, but the pcurves have to meet too.
#[test]
fn two_wedges_on_a_turned_spline_close() {
    let s = after("process-step", "pole-turnedspline-pair-bare-0184_turned_sound");
    for f in Explorer::find(&s, ShapeEnum::Face) {
        let f = as_f(&f.oriented(Orientation::Forward));
        for w in TIter::of(&f) {
            closes(&as_w(&w), &f);
        }
    }
}

/// STEP files whose wires on some balls run the wrong way round. OCCT keeps the small face, as the solid needs it.
#[test]
fn balls_whose_wires_run_the_wrong_way() {
    volume_is(&after("process-step", "halves6_tiny_steplike_turned"), 3.023688418166794e-06);
    volume_is(&after("process-step", "polecuts6_tiny_steplike_turned"), 4.452826750448053e-07);
}

// ---- where OCCT is wrong too ----

/// Faces round a pole, with all but a wedge of the surface, caps, and mirrored and stacked designs, against their formulas.
#[test]
fn healed_and_joined_bodies_have_their_size() {
    for c in &golden("heal_check3_sizes") {
        let (op, on) = (c["op"].as_str().unwrap(), c["body"].as_str().unwrap());
        let text = read_text(c["text"].as_str().unwrap()).unwrap();
        let s = ops::by_sectors(|| ops::run(op, &text, &mut String::new())).unwrap();
        assert!(occt_check::Analyzer::new(&s, true).unwrap().is_valid_shape().unwrap(), "{op} {on} is not valid");
        let (got, right) = match (c["area"].as_f64(), c["volume"].as_f64()) {
            (Some(a), _) => (occt_gprop::brep_gprop::surface_properties(&s, false).unwrap().mass(), a),
            (_, v) => (occt_gprop::brep_gprop::volume_properties(&s, false, false).unwrap().mass(), v.unwrap()),
        };
        // The area of a turned spline is only measured to three or four digits.
        assert!((got - right).abs() < 1e-3 * right, "{op} {on}: {got}, right is {right}");
    }
}

/// Two caps of a cone, each with one wire that goes round and no seam to the tip. The area lies between the wire, whose
/// pcurves are straight, and the tip.
#[test]
fn a_cap_of_a_cone_reaches_to_its_tip() {
    let cases = golden("heal_check2");
    let c = cases.iter().find(|c| c["body"] == "cap-cone-014_nested_noseam").unwrap();
    let s = read_text(c["text"].as_str().unwrap()).unwrap();
    let mut right = 0.;
    for f in Explorer::find(&s, ShapeEnum::Face) {
        let f = as_f(&f.oriented(Orientation::Forward));
        let surf = surface_of(&f).unwrap();
        let Surface::Cone(cone) = &*surf else { panic!("no cone") };
        let (r, slope) = (cone.ref_radius(), cone.semi_angle().sin());
        // From the axis outwards, for one unit of the angle.
        let to_tip = |v: f64| (r + slope * v).powi(2) / (2. * slope.abs());
        for e in Explorer::find(&f, ShapeEnum::Edge) {
            let (c, a, b) = pcurve(&as_e(&e), &f);
            let c = c.unwrap();
            let [p, m, q] = [a, (a + b) / 2., b].map(|t| c.value(t).unwrap());
            right += (q.x() - p.x()).abs() * (to_tip(p.y()) + 4. * to_tip(m.y()) + to_tip(q.y())) / 6.;
        }
    }
    area_is(&ops::by_sectors(|| ops::run("faces", &s, &mut String::new())).unwrap(), right);
}

const BOTH: &str = "heal_check2_occt_wrong_too";

/// Two cones, one on the other, that are pieces of one. V runs along the slant, the pcurves are moved by the way along the axis.
#[test]
fn cones_on_each_other_keep_their_volume() {
    volume_is(&after_in(BOTH, "unify", "cones2038_small_sound"), 0.00031080584778067226);
}

#[test]
fn more_mirrored_halves_keep_their_volume() {
    volume_is(&after_in(BOTH, "unify", "halves1122_tiny_sound"), 3.4260410598417037e-06);
}

/// Three faces of a bend lie on one cylinder, side by side, and have one pcurve at each common edge.
#[test]
fn a_bend_cut_by_angles_keeps_its_volume() {
    for op in ["process-split", "divide-area"] {
        volume_is(&after_in(BOTH, op, "bends2014_placed_sound"), 357.20150056518423);
    }
}

#[test]
fn a_closed_cone_cut_keeps_its_volume() {
    volume_is(&after_in(BOTH, "divide-closed", "cones2042_here_sound"), 947.1518479893059);
}

// ---- answers without a kernel ----

/// Each edge of a wire begins in the parameters where the one before it ends.
fn closes(w: &Wire, f: &Face) {
    let mut ends: Vec<(Pnt2d, Pnt2d)> = vec![];
    let wd = occt_shapeanalysis::shape_extend::WireData::from_wire(w, true, true).0;
    for i in 1..=wd.nb_edges() {
        let e = wd.edge(i);
        let (c, a, b) = pcurve(&e, f);
        let c = c.unwrap();
        let (a, b) = if e.orientation() == Orientation::Reversed { (b, a) } else { (a, b) };
        ends.push((c.value(a).unwrap(), c.value(b).unwrap()));
    }
    for i in 0..ends.len() {
        let (p, q) = (ends[i].1, ends[(i + 1) % ends.len()].0);
        assert!(p.distance(&q) < 1e-3, "edge {} ends at {p:?}, the next one begins at {q:?}", i + 1);
    }
}

/// An edge that a face on a torus uses twice, and that is no isoline: it gets two pcurves, so that one of them can be moved to
/// the other side of the seam later.
#[test]
fn a_seam_has_two_pcurves() {
    let torus = ToroidalSurface::new(Ax3::from_pnt_dir(Pnt::new(0., 0., 0.), Dir::DZ), 5., 2.).unwrap();
    let f = Builder.make_face_loc(Some(Arc::new(Surface::Torus(torus))), &Location::default(), CONFUSION);
    let line = Line::from_pnt_dir(Pnt::new(7., 0., 0.), Dir::DX);
    let e = Builder.make_edge(Some(Arc::new(Curve::Line(line))), CONFUSION);
    Builder.range(&e, 0., 1., false).unwrap();
    let slanted = BSplineCurve2d::new(vec![Pnt2d::new(0., 0.), Pnt2d::new(0.7, 2.)], vec![0., 1.], vec![2, 2], 1, false).unwrap();
    Builder.update_edge_pcurve_face(&e, Some(Arc::new(Curve2d::BSpline(slanted))), &f, CONFUSION).unwrap();
    assert!(ShapeFixEdge::new().fix_add_pcurve_face(&e, &f, true, 1e-7).unwrap());
    let (one, two) = (pcurve(&e, &f).0.unwrap(), pcurve(&as_e(&e.reversed()), &f).0.unwrap());
    assert!(!Arc::ptr_eq(&one, &two));
}

/// The rounded corner of a box: an eighth of a ball, given with its pcurves and without the edge at the pole. The wire comes
/// as an explorer hands it out of a face that is turned round, so it runs against the surface.
#[test]
fn a_corner_whose_wire_runs_against_the_surface_closes() {
    let ball = Arc::new(Surface::Sphere(SphericalSurface::new(Ax3::from_pnt_dir(Pnt::new(0., 0., 0.), Dir::DZ), 1.).unwrap()));
    let f = Builder.make_face_loc(Some(ball.clone()), &Location::default(), CONFUSION);
    let at = |u: f64, v: f64| Builder.make_vertex(&ball.value(u, v).unwrap(), CONFUSION);
    let (pole, a, b) = (at(0., -PI / 2.), at(0., 0.), at(PI / 2., 0.));
    let edge = |p: [f64; 2], q: [f64; 2], from: &Vertex, to: &Vertex| {
        let c = Arc::new(Curve2d::BSpline(BSplineCurve2d::new(vec![Pnt2d::new(p[0], p[1]), Pnt2d::new(q[0], q[1])], vec![0., PI / 2.], vec![2, 2], 1, false).unwrap()));
        let e = Builder.make_edge_empty();
        Builder.add(&e, &from.oriented(Orientation::Forward)).unwrap();
        Builder.add(&e, &to.oriented(Orientation::Reversed)).unwrap();
        Builder.update_edge_pcurve_face(&e, Some(c), &f, CONFUSION).unwrap();
        Builder.range(&e, 0., PI / 2., false).unwrap();
        occt_shapeanalysis::shape_build::ShapeBuildEdge.build_curve3d(&e);
        e
    };
    let w = Builder.make_wire();
    let (rim, up, down) = (edge([0., 0.], [PI / 2., 0.], &a, &b), edge([0., -PI / 2.], [0., 0.], &pole, &a), edge([PI / 2., -PI / 2.], [PI / 2., 0.], &pole, &b));
    for e in [rim, as_e(&down.reversed()), up] {
        Builder.add(&w, &e).unwrap();
    }
    for w in [w.clone(), as_w(&w.reversed())] {
        let mut fix = ShapeFixWire::from_wire_face(&w, &f, 1e-7).unwrap();
        fix.perform().unwrap();
        assert_eq!(fix.nb_edges(), 4);
        closes(&fix.wire(), &f);
    }
}

/// The wire round a cylinder, whose edges all have vertices of their own. The seam stands in it twice. Wherever the wire
/// begins, and whichever way round it runs, `ShapeFixEdgeConnect` gives it two vertices, each at the ends of its curves.
#[test]
fn edges_of_a_cylinder_are_connected_in_place() {
    let v = |z: f64| Builder.make_vertex(&Pnt::new(2., 0., z), CONFUSION);
    let edge = |c: Curve, last: f64, a: f64, b: f64| {
        let e = Builder.make_edge(Some(Arc::new(c)), CONFUSION);
        Builder.add(&e, &v(a).oriented(Orientation::Forward)).unwrap();
        Builder.add(&e, &v(b).oriented(Orientation::Reversed)).unwrap();
        Builder.range(&e, 0., last, false).unwrap();
        e
    };
    let ring = |z: f64| {
        let c = Circle::new(Ax2::from_pnt_dir(Pnt::new(0., 0., z), Dir::DZ), 2.).unwrap();
        edge(Curve::Circle(c), 2. * PI, z, z)
    };
    for first in 0..4 {
        for reversed in [false, true] {
            let seam = edge(Curve::Line(Line::from_pnt_dir(Pnt::new(2., 0., 0.), Dir::DZ)), 5., 0., 5.);
            let mut edges = [ring(0.), seam.clone(), as_e(&ring(5.).reversed()), as_e(&seam.reversed())];
            edges.rotate_left(first);
            if reversed {
                edges.reverse();
                edges = edges.map(|e| as_e(&e.reversed()));
            }
            let w = Builder.make_wire();
            edges.iter().for_each(|e| Builder.add(&w, e).unwrap());
            w.set_closed(true);
            let mut fix = occt_shapefix::ShapeFixEdgeConnect::new();
            fix.add_shape(&w);
            fix.build().unwrap();
            let mut vertices = IndexedMapOfShape::new();
            top_exp::map_shapes(&w, ShapeEnum::Vertex, &mut vertices);
            assert_eq!(vertices.extent(), 2, "begins at {first}, reversed {reversed}");
            for e in &edges {
                let (c, a, b) = curve3d(e);
                let (c, (from, to)) = (c.unwrap(), top_exp::vertices(&as_e(&e.oriented(Orientation::Forward)), false));
                for (v, t) in [(from, a), (to, b)] {
                    let far = bt::pnt(&v).distance(&c.value(t).unwrap());
                    assert!(far <= bt::tolerance_vertex(&v), "begins at {first}, reversed {reversed}: a vertex {far} away");
                }
            }
        }
    }
}
