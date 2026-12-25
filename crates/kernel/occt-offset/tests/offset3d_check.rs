// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! Whole offsets of other random bodies than those of `offset3d_bodies` against OCCT (`oracle/offset3d_check.cpp`), and
//! of bodies whose offset is known without a kernel, against points and volumes (`oracle/offset3d_known.cpp`).

mod offset3d;
mod offset3d_whole;

use std::collections::BTreeMap;

use occt_brepadaptor::{BRepAdaptorCurve, BRepAdaptorSurface};
use occt_brepalgo::NormalProjection;
use occt_check::Analyzer;
use occt_classify::brep_class3d::SolidClassifier;
use occt_geom::geom2d::GeomCurve2d;
use occt_gp::{Pnt, Vec3};
use occt_gprop::brep_gprop;

use occt_testkit::{f, fs, golden};
use occt_topo::brep::tool as bt;
use occt_topo::{topods, Explorer, Shape, ShapeEnum, State};
use offset3d::{map, read, text};
use offset3d_whole::{compare, run};
use serde_json::Value;

fn golden_name(name: &str) -> String {
    std::env::var("OFFSET_GOLDEN").unwrap_or_else(|_| name.to_string())
}

/// Plates, housings, letters, threads, bodies that touch, over seams and poles, splines, mirrored, tiny, huge, open.
#[test]
#[ignore = "needs OCCT_GOLDENS"]
fn other_bodies_as_occt() {
    compare(&golden_name("offset3d_check"));
}

/// Enclosures, gears, letters on rods, pipes, drafted bodies, results of offsets, voids and inner parts, sheets, coils,
/// conic borders, far away, tiny and huge, with offsets that are sizes of the body (`oracle/offset3d_second.cpp`).
#[test]
#[ignore = "needs OCCT_GOLDENS"]
fn second_bodies_as_occt() {
    compare(&golden_name("offset3d_second"));
}

/// Bores beside seams, faces that are parts of spline surfaces, slanted prisms.
#[test]
#[ignore = "needs OCCT_GOLDENS"]
fn bodies_beside_seams_as_occt() {
    compare("offset3d_second_seams");
}

/// Spline faces without a tangent or a normal at a corner, along a border or in a whole part.
#[test]
#[ignore = "needs OCCT_GOLDENS"]
fn folded_faces_as_occt() {
    compare("offset3d_second_folded");
}

/// A body of `offset3d_fault_damaged`, in which one number was made another. Any result or error will do.
fn damaged(name: &str) {
    let c = golden("offset3d_fault_damaged").into_iter().find(|c| c["name"] == name).unwrap();
    let _ = run(&read(&c["in"]), &c["runs"][0]);
}

#[test]
#[ignore = "fault: FClass2d asks for the second point of an arc from 0 to 1e10, and there is none; OCCT ends there"]
fn an_edge_with_a_far_end_does_not_panic() {
    damaged("far_end");
}

#[test]
#[ignore = "fault: Inter3D asks a pave filler that could not start for its data (a knot at 1e100); OCCT ends there"]
fn a_curve_with_a_far_knot_does_not_panic() {
    damaged("far_knot");
}

/// Poles on turned, spline and Bezier surfaces, tubes, lofts that end in a point.
#[test]
#[ignore = "needs OCCT_GOLDENS"]
fn bodies_with_poles_as_occt() {
    compare("offset3d_check_poles");
}

#[test]
#[ignore = "needs OCCT_GOLDENS"]
fn known_bodies_as_occt() {
    compare(&golden_name("offset3d_known"));
}

/// A piece of a round body, hollow with one face open, as datum calls it: a crossing has second derivatives that are no
/// numbers. OCCT comes back with a result (not a valid one).
#[test]
fn a_crossing_with_a_pole_does_not_panic() {
    compare("offset3d_fault_panic");
}

/// OCCT ends there; the port has to have an error.
#[test]
fn a_pipe_without_a_section_does_not_panic() {
    let c = golden("offset3d_fault_crash").remove(0);
    assert!(run(&read(&c["in"]), &c["runs"][0]).is_err());
}

/// Two offset surfaces far away from each other, crossed from starts that are no numbers. OCCT has an error after 0.2 s.
#[test]
fn a_walk_from_no_numbers_ends() {
    compare("offset3d_fault_hang");
}

/// Two Bezier faces, whose section lines are approximated with their tangents, and a body with a section line over a seam.
#[test]
fn crossings_as_occt() {
    compare("offset3d_fault_other");
}

/// How many of the points (x, y, z, inside) are on the wrong side of the body.
fn wrong_points(s: &Shape, points: &[Vec<f64>]) -> usize {
    let Ok(mut c) = SolidClassifier::new(s) else { return points.len() };
    let wrong = |p: &&Vec<f64>| {
        let state = c.perform(&Pnt::new(p[0], p[1], p[2]), 1e-7).map(|()| c.state());
        !matches!((state, p[3] != 0.0), (Ok(State::In), true) | (Ok(State::Out), false))
    };
    points.iter().filter(wrong).count()
}

/// The offset has to hold the points inside of the right one, and none outside, and to have its volume. Where OCCT's
/// result is the same wrong one, it is only counted.
#[test]
#[ignore = "needs OCCT_GOLDENS"]
fn known_bodies_are_right() {
    let mut count = BTreeMap::<String, [usize; 4]>::new();
    let mut fails = Vec::new();
    for c in golden(&golden_name("offset3d_known")) {
        let name = c["name"].as_str().unwrap();
        for (k, r) in c["runs"].as_array().unwrap().iter().enumerate() {
            if r["e"] == "crash" {
                continue;
            }
            let Ok(m) = run(&read(&c["in"]), r) else { continue };
            if !m.is_done() || m.shape().is_null() {
                continue;
            }
            let n = count.entry(name.split('_').next().unwrap().to_string()).or_default();
            n[0] += 1;
            let s = m.shape();
            let points: Vec<Vec<f64>> = r["p"].as_array().unwrap().iter().map(fs).collect();
            let wrong = wrong_points(s, &points);
            let volume = brep_gprop::volume_properties(s, false, false).map_or(f64::NAN, |g| g.mass());
            let right = r["v"].as_f64().unwrap();
            let volume_wrong = right >= 0.0 && !((volume - right).abs() < 1e-5 * right.max(1.0));
            if wrong == 0 && !volume_wrong {
                continue;
            }
            let valid = Analyzer::new(s, true).is_ok_and(|a| a.is_valid_shape().unwrap_or(false));
            let as_occt = r["s"].as_str() == Some(&text(s));
            n[1] += 1;
            n[2] += usize::from(valid);
            n[3] += usize::from(!as_occt);
            let what = format!(
                "{name} #{k} o{} j{} i{} c{}: {wrong} of {} points wrong, volume {volume} right {right}, valid {valid}, as OCCT {as_occt}",
                r["o"], r["j"], r["i"], r["c"], points.len()
            );
            println!("{what}");
            if !as_occt {
                fails.push(what);
            }
        }
    }
    for (kind, [all, wrong, valid, other]) in count {
        println!("{kind}: {all} results, {wrong} wrong, {valid} of them called valid, {other} of them not as OCCT's");
    }
    assert!(fails.is_empty(), "{} wrong that are right in OCCT: {fails:#?}", fails.len());
}


/// Every point of a normal projection lies below a point of the curve it comes from, along the normal of its face. The
/// largest distance of the curve from that normal, and how many edges there are.
fn off_normal(c: &Value) -> Result<(f64, usize), Box<dyn std::error::Error>> {
    let body = read(&c["body"]);
    let mut p = NormalProjection::from_shape(&body);
    for e in map(&read(&c["in"]), ShapeEnum::Edge).iter() {
        p.add(e)?;
    }
    p.set_max_distance(f(&c["max"]));
    p.compute3d(c["with3d"] != 0);
    p.set_limit(c["limit"] != 0);
    p.build()?;
    let (mut worst, mut n) = (0.0f64, 0);
    for x in Explorer::find(p.projection(), ShapeEnum::Edge) {
        let e = topods::edge(&x)?;
        let face = topods::face(p.couple(&e)?)?;
        let (Some(pc), first, last, _) = bt::curve_on_surface(&e, &face) else { continue };
        let from = BRepAdaptorCurve::new(&topods::edge(p.ancestor(&e)?)?)?;
        let surface = BRepAdaptorSurface::new(&face, false)?;
        let (a, b) = (from.first_parameter(), from.last_parameter());
        n += 1;
        for i in 0..7 {
            let uv = pc.value(first + (last - first) * i as f64 / 6.0)?;
            let d = surface.d1(uv.x(), uv.y())?;
            let mut normal = d.d1u.crossed(&d.d1v);
            if normal.magnitude() < 1e-9 {
                continue;
            }
            normal.normalize()?;
            let off = |t: f64| from.d0(t).map_or(f64::MAX, |q| Vec3::from_points(&d.p, &q).crossed(&normal).magnitude());
            let (mut t, mut step) = (a, (b - a) / 400.0);
            for k in 0..=400 {
                let u = a + (b - a) * k as f64 / 400.0;
                if off(u) < off(t) {
                    t = u;
                }
            }
            while step > 1e-12 {
                let better = [t - step, t + step].into_iter().filter(|u| *u >= a && *u <= b).find(|u| off(*u) < off(t));
                match better {
                    Some(u) => t = u,
                    None => step /= 2.0,
                }
            }
            worst = worst.max(off(t));
        }
    }
    Ok((worst, n))
}

/// Where OCCT throws (`has_seam` in DEPARTURES.md) the port's projections are as exact as elsewhere. The others are those
/// of OCCT, and some of them are farther off.
#[test]
#[ignore = "needs OCCT_GOLDENS"]
fn projections_are_normal() {
    let (mut edges, mut made, mut more) = (0, 0, 0);
    let mut fails = Vec::new();
    for c in golden(&golden_name("offset3d_check_normproj")) {
        let what = format!("{} {}", c["name"], c["n"]);
        match off_normal(&c) {
            Ok((worst, n)) => {
                edges += n;
                made += 1;
                more += usize::from(c["done"] == "x");
                if worst > 1e-3 {
                    println!("{what}: {worst:e} off, OCCT {}", c["done"]);
                }
                if worst > 1e-2 && c["done"] == "x" {
                    fails.push(format!("{what}: {worst:e}"));
                }
            }
            Err(e) if c["done"] != "x" => fails.push(format!("{what}: {e}, OCCT {}", c["done"])),
            Err(_) => {}
        }
    }
    println!("{made} projections with {edges} edges, {more} of them where OCCT throws");
    assert!(fails.is_empty(), "{} wrong: {fails:#?}", fails.len());
}
