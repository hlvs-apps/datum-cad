// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! Sweeps and lofts of outlines as modelled parts have them: mirrored, offset, rational. What is right comes from a
//! formula or from what OCCT says of the same input (`oracle/check_sweeps_solids.cpp`).

#![allow(dead_code, clippy::duplicate_mod)] // of the tests taken in only what is needed

#[path = "draft.rs"]
mod draft;
#[path = "pipeshell.rs"]
mod pipeshell;

use std::f64::consts::PI;
use std::panic::{catch_unwind, AssertUnwindSafe};
use std::sync::Arc;

use occt_brepbuilder::make_edge::MakeEdge;
use occt_brepbuilder2::find_surface::make_face_wire;
use occt_brepbuilder2::make_wire::MakeWire;
use occt_brepbuilder2::modifier::api::Transform;
use occt_brepfill::api::{MakePipe, MakePipeShell, ThruSections};
use occt_brepfill::brep_fill;
use occt_classify::brep_class3d::SolidClassifier;
use occt_geomfill::law::{LawFunc, LawLinear};
use occt_geom::{BSplineCurve, Circle, Curve, Ellipse, OffsetCurve};
use occt_gprop::brep_gprop::volume_properties_eps;
use occt_gp::{Ax2, Dir, Pnt, Trsf, Vec3};
use occt_topo::top_abs::{ShapeEnum, State};
use occt_topo::top_exp::Explorer;
use occt_topo::topods::{self, Edge, Shape, Wire};
use occt_topo::brep::tool;

fn edge(c: Curve) -> Edge {
    MakeEdge::curve(&Arc::new(c)).unwrap().edge().unwrap().clone()
}

fn wire(e: &[Edge]) -> Wire {
    MakeWire::from_edges(e).unwrap().wire().unwrap().clone()
}

fn line(a: Pnt, b: Pnt) -> Edge {
    MakeEdge::from_points(&a, &b).unwrap().edge().unwrap().clone()
}

fn ellipse(a: f64, b: f64, z: f64) -> Ellipse {
    Ellipse::new(Ax2::new(Pnt::new(0., 0., z), Dir::DZ, Dir::DX).unwrap(), a, b).unwrap()
}

/// The length of an ellipse, by the trapezoidal rule: it converges fast for a period.
fn girth(a: f64, b: f64) -> f64 {
    let n = 2000;
    (0..n).map(|i| 2. * PI * i as f64 / n as f64).map(|t: f64| (a * t.sin()).hypot(b * t.cos())).sum::<f64>() * 2. * PI / n as f64
}

fn largest_tolerance(s: &Shape) -> f64 {
    let mut x = Explorer::new(s, ShapeEnum::Edge, ShapeEnum::Shape);
    let mut most = 0f64;
    while x.more() {
        most = most.max(tool::tolerance_edge(&topods::edge(x.current()).unwrap()));
        x.next();
    }
    most
}

/// A plate whose outline is the parallel of an ellipse, swept upwards, as it is and mirrored. The parallel lies at a
/// distance d outside: its area is that of the ellipse, plus d times the girth, plus that of a circle with the radius d.
fn plates(mirrored: bool) -> Vec<String> {
    let mut bad = Vec::new();
    for (a, b, d, h) in [(8., 5., 1., 4.), (30., 12., 2.5, 10.), (3., 2., -0.4, 1.), (100., 60., 20., 7.)] {
        let c = OffsetCurve::new(Arc::new(Curve::Ellipse(ellipse(a, b, 0.))), d, Dir::DZ, false).unwrap();
        let face = make_face_wire(&wire(&[edge(Curve::Offset(c))]), true).unwrap().1.unwrap();
        let mut spine = wire(&[line(Pnt::new(0., 0., 0.), Pnt::new(0., 0., h))]);
        let mut face = face.into_shape();
        if mirrored {
            let mut t = Trsf::default();
            t.set_mirror_ax2(&Ax2::new(Pnt::new(1., 0., 0.), Dir::DX, Dir::DY).unwrap());
            face = Transform::new(&face, &t, true).unwrap().shape().unwrap().clone();
            spine = topods::wire(Transform::new(spine.as_shape(), &t, true).unwrap().shape().unwrap()).unwrap();
        }
        let s = MakePipe::new(&spine, &face).unwrap().shape().clone();
        let area = PI * a * b + d * girth(a, b) + PI * d * d;
        let volume = volume_properties_eps(&s, 1e-8, false, false).unwrap().0.mass().abs();
        if (volume - area * h).abs() > 1e-6 * area * h {
            bad.push(format!("{a} {b} {d}: volume {volume}, right is {}", area * h));
        }
        let t = largest_tolerance(&s);
        if t > 1e-5 {
            bad.push(format!("{a} {b} {d}: an edge has the tolerance {t}"));
        }
        // On the x axis, on both sides of the outline.
        let mut inside = SolidClassifier::new(&s).unwrap();
        for (x, right) in [(a + d - 0.3 * d.abs(), State::In), (a + d + 0.3 * d.abs(), State::Out)] {
            let x = if mirrored { 2. - x } else { x };
            inside.perform(&Pnt::new(x, 0., 0.4 * h), 1e-7).unwrap();
            if inside.state() != right {
                bad.push(format!("{a} {b} {d}: x = {x} is {:?}, right is {right:?}", inside.state()));
            }
        }
    }
    bad
}

#[test]
fn plates_with_offset_outlines() {
    assert_eq!(plates(false), Vec::<String>::new());
}

/// `BRep_Tool::CurveOnPlane` (`trimmed_on_plane`) lays the parallel to the other side when the plane of a mirrored face
/// has a left-handed frame. The tolerance of the edge then grows to twice the offset.
#[test]
#[ignore = "fault: the curve of an offset outline on a mirrored plane lies on the wrong side, twice the offset away"]
fn mirrored_plates_with_offset_outlines() {
    assert_eq!(plates(true), Vec::<String>::new());
}

/// A closed spline of the third degree, and a circle as a rational one of the second, as a STEP file has it.
fn free_and_round() -> [Wire; 2] {
    let p = [(10.591, -2.433), (9.545, 2.068), (7.249, 5.164), (1.586, 6.386), (-5.223, 8.564), (-8.278, 1.289), (-6.716, -4.916), (0.423, -10.722), (4.507, -3.854)];
    let knots = vec![0., 5.4221581640809458, 11.28947491449556, 17.32566978602269, 23.606673889116571, 29.807148968044391, 37.036693186818987, 43.854820636040138, 50.23505685552518];
    let mut mults = vec![1; 9];
    (mults[0], mults[8]) = (2, 2);
    let free = BSplineCurve::new(p.map(|q| Pnt::new(q.0, q.1, 0.)).to_vec(), knots, mults, 3, true).unwrap();
    let r = 10.;
    let corner = (0..6)
        .map(|i| (PI / 3. * i as f64, if i % 2 == 0 { r } else { 2. * r }))
        .map(|(a, q)| Pnt::new(q * a.cos(), q * a.sin(), 6.))
        .collect();
    let round = BSplineCurve::new_rational(corner, vec![1., 0.5, 1., 0.5, 1., 0.5], vec![0., 2. * PI / 3., 4. * PI / 3., 2. * PI], vec![2; 4], 2, true, true).unwrap();
    [wire(&[edge(Curve::BSpline(free))]), wire(&[edge(Curve::BSpline(round))])]
}

/// Both curves are periodic. When the knots of one fall on those of the other but for the last digit,
/// `GeomFill_Profiler` cannot give them the same poles. OCCT is not done then.
#[test]
#[ignore = "fault: index out of bounds in GeomFillGenerator::perform, from ThruSections and brep_fill::shell"]
fn a_rational_circle_and_a_closed_spline() {
    let mut bad = Vec::new();
    for how in 0..18 {
        let run = || -> occt_brepfill::Result<()> {
            let [mut a, mut b] = free_and_round();
            if how % 2 == 1 {
                std::mem::swap(&mut a, &mut b);
            }
            let how = how / 2;
            if how == 8 {
                return brep_fill::shell(&a, &b).map(|_| ());
            }
            let mut mk = ThruSections::new(true, how & 1 > 0, 1e-6);
            mk.check_compatibility(how & 2 > 0);
            mk.set_smoothing(how & 4 > 0);
            mk.add_wire(&a);
            mk.add_wire(&b);
            mk.build()
        };
        if catch_unwind(AssertUnwindSafe(run)).is_err() {
            bad.push(how);
        }
    }
    assert!(bad.is_empty(), "panics in {bad:?}");
}

/// `BRepFill::Axe`: the frame stands where the spine is nearest to the profile. OCCT takes the first minimum among the
/// extrema of the distance, not the first extremum.
#[test]
#[ignore = "fault: the place of the profile is the first extremum of the distance, also when it is the farthest point"]
fn the_place_of_a_profile_at_a_curved_spine() {
    let mut bad = Vec::new();
    let (a, b) = (8., 5.);
    let spine = wire(&[edge(Curve::Ellipse(ellipse(a, b, 0.)))]);
    for i in 0..24 {
        let t = 2. * PI * (i as f64 + 0.37) / 24.;
        let on = Pnt::new(a * t.cos(), b * t.sin(), 0.);
        // Half a millimetre outside, upright to the spine.
        let n = Vec3::new(b * t.cos(), a * t.sin(), 0.).normalized().unwrap() * 0.5;
        let p = Pnt::new(on.x() + n.x(), on.y() + n.y(), 0.);
        let profile = wire(&[line(p, Pnt::new(p.x() + n.x(), p.y() + n.y(), 1.))]);
        let (at, _) = brep_fill::axe(spine.as_shape(), &profile, 1e-7).unwrap();
        let off = at.location().distance(&on);
        if off > 1e-6 {
            bad.push(format!("{i}: {off} away from the nearest point"));
        }
    }
    assert!(bad.is_empty(), "{bad:#?}");
}

/// A section that shrinks to a point: a cone and a pyramid, straight and bent. The centre of the section runs along the
/// path, so the volume is a third of the area times the length.
#[test]
#[ignore = "fault: a law that ends or begins at 0 is refused, 'gp_Trsf::SetScaleFactor'"]
fn sections_that_shrink_to_a_point() {
    let mut bad = Vec::new();
    let straight = wire(&[line(Pnt::new(0., 0., 0.), Pnt::new(0., 0., 10.))]);
    let ax = Ax2::new(Pnt::new(20., 0., 0.), Dir::DY, Dir::new(-1., 0., 0.).unwrap()).unwrap();
    let arc = MakeEdge::curve_params(&Arc::new(Curve::Circle(Circle::new(ax, 20.).unwrap())), 0., 1.5).unwrap();
    let bent = wire(&[arc.edge().unwrap().clone()]);
    let corners = [(-2., -1.5), (2., -1.5), (2., 1.5), (-2., 1.5)].map(|q| Pnt::new(q.0, q.1, 0.));
    let round = wire(&[edge(Curve::Circle(Circle::new(Ax2::new(Pnt::new(0., 0., 0.), Dir::DZ, Dir::DX).unwrap(), 3.).unwrap()))]);
    let flat = wire(&[0, 1, 2, 3].map(|i| line(corners[i], corners[(i + 1) % 4])));
    for (pn, profile, area) in [("circle", &round, 9. * PI), ("rectangle", &flat, 12.)] {
        for (sn, spine, length) in [("straight", &straight, 10.), ("bent", &bent, 30.)] {
            for (from, to) in [(1., 0.), (0., 1.)] {
                // OCCT cannot begin with a point and a section of several edges either.
                if from == 0. && pn == "rectangle" {
                    continue;
                }
                let run = || -> occt_brepfill::Result<f64> {
                    let mut mk = MakePipeShell::new(spine);
                    mk.set_mode_frenet(true)?;
                    mk.set_law(profile.as_shape(), LawFunc::Linear(LawLinear::with_values(0., from, 1., to)), false, false)?;
                    mk.build()?;
                    mk.make_solid()?;
                    Ok(volume_properties_eps(mk.shape(), 1e-7, false, false)?.0.mass().abs())
                };
                let right = area * length / 3.;
                match run() {
                    Ok(v) if (v - right).abs() < 1e-5 * right => {}
                    r => bad.push(format!("{pn} {sn} {from} to {to}: {:?}, right is {right}", r.map_err(|e| e.to_string()))),
                }
            }
        }
    }
    assert!(bad.is_empty(), "{bad:#?}");
}

/// Two sections at the same place. OCCT makes a ruled loft with walls of no height; the direction from one to the other
/// is asked for here, and there is none.
#[test]
#[ignore = "fault: ruled lofts with two equal arcs at one place are refused, 'gp_Vec::Angle'"]
fn ruled_lofts_with_a_section_twice() {
    let circle = |z: f64, r: f64| wire(&[edge(Curve::Circle(Circle::new(Ax2::new(Pnt::new(0., 0., z), Dir::DZ, Dir::DX).unwrap(), r).unwrap()))]);
    let mut mk = ThruSections::new(true, true, 1e-6);
    for (z, r) in [(0., 2.5), (0., 2.5), (4.5, 3.5), (6.5, 2.5)] {
        mk.add_wire(&circle(z, r));
    }
    mk.build().unwrap();
    let part = |h: f64, a: f64, b: f64| PI * h / 3. * (a * a + a * b + b * b);
    let right = part(4.5, 2.5, 3.5) + part(2., 3.5, 2.5);
    let got = volume_properties_eps(mk.shape(), 1e-7, false, false).unwrap().0.mass().abs();
    assert!((got - right).abs() < 1e-6 * right, "volume {got}, right is {right}");
}

/// The stored cases of one fault against OCCT's answers.
fn as_occt(fault: &str) {
    let mut t = draft::common::Tally::default();
    for c in occt_testkit::golden("check_sweeps_solids_faults") {
        if c["fault"] == fault {
            draft::run(&c, &mut t).unwrap();
        }
    }
    assert!(t.cases > 0);
    assert!(t.bad.is_empty(), "{:#?}", t.bad);
}

/// A skin at an angle, cut by a plane. `IntTools_FaceFace::MakeCurve` asks of each 2D curve whether it crosses itself
/// (`IsCurveValid`), and approximates once more, without the surfaces, if it does. Only for planes; that is left out.
#[test]
#[ignore = "fault: IntTools_FaceFace leaves out IsCurveValid, so the crossing of a plane and a spline surface is another curve"]
fn a_spline_wall_cut_by_a_plane() {
    as_occt("section");
}

/// A skin on an offset curve up to a body. `ComputeTrsf` takes the box of the edge as BRepAdaptor_Curve gives it, by
/// points on the curve, not that of the moved curve.
#[test]
#[ignore = "fault: the skin on an offset curve reaches less far than OCCT's"]
fn a_skin_on_an_offset_curve() {
    as_occt("reach");
}

/// Builds the pipe shells of one fault, and their solids.
fn pipe_shells(fault: &str) -> Vec<Result<Shape, String>> {
    let cases = occt_testkit::golden("check_sweeps_solids_faults");
    let run = |c: &serde_json::Value| -> occt_brepfill::Result<Shape> {
        let mut mk = pipeshell::set_up(c, &pipeshell::inputs(c))?;
        mk.build()?;
        mk.make_solid()?;
        Ok(mk.shape().clone())
    };
    let told = |c| match catch_unwind(AssertUnwindSafe(|| run(c))) {
        Ok(r) => r.map_err(|e| e.to_string()),
        Err(_) => Err("panic".into()),
    };
    cases.iter().filter(|c| c["fault"] == fault).map(told).collect()
}

/// Round the rim of a plate with round corners and mitred bends. A vertex of the grid is missing: OCCT raises.
#[test]
#[ignore = "fault: Sweep::update_vertex asks a vertex that is not there for its point and panics"]
fn a_rim_with_a_missing_vertex() {
    let r = pipe_shells("no vertex");
    assert!(r.len() == 1 && !matches!(&r[0], Err(e) if e == "panic"), "panics");
}

/// A path with a bend of 0.0107 rad among others, mitred. OCCT makes a valid solid of it.
#[test]
#[ignore = "fault: round walls that meet at less than 0.02 rad (occt-intss, near_parallel_starts) leave a body that is not valid"]
fn a_mitred_path_with_a_small_bend() {
    for s in pipe_shells("bend") {
        let s = s.unwrap();
        assert!(occt_check::Analyzer::new(&s, true).unwrap().is_valid(&s).unwrap());
    }
}
