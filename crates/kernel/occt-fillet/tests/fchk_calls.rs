// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//
// SPDX-License-Identifier: LGPL-2.1-only WITH OCCT-exception-1.0

//! `MakeFillet` and `MakeChamfer` in all their ways on hard bodies, against `oracle/fchk_calls.cpp`: as the plain port, the
//! same shape, history and answers about the contours; with the repairs, no shape that OCCT makes sound is lost, and the
//! volume is that of a formula where the oracle has one.
//!
//! `ONLY=<number>` and `CALL=<number>` pick cases, `KEEP=<folder>` keeps the body and the shape, `FILE=<path>` takes other
//! answers, `OUT=<path>` gets a line for each call.

#[path = "chfi3d_core/common.rs"]
#[allow(dead_code)]
mod common;

use std::panic::{catch_unwind, AssertUnwindSafe};
use std::time::Instant;

use common::{map, read, side_by_side};
use occt_blend::chfids::ChamfMode;
use occt_check::Analyzer;
use occt_fillet::{FilletShape, LocalOperation, MakeChamfer, MakeFillet, Result};
use occt_geom::GeomCurve;
use occt_gp::Pnt2d;
use occt_gprop::brep_gprop;
use occt_shapeupgrade::UnifySameDomain;
use occt_topo::brep::tool as brep_tool;
use occt_topo::{brep_tools, top_exp, topods, Edge, Face, IndexedMapOfShape, Shape, ShapeEnum};
use serde_json::{json, Value};

/// What a call gives.
enum Answer {
    AddThrows(usize),
    Throws(String),
    NotDone(String, Option<Shape>),
    /// Also a shape that the operation refuses because it is damaged: the last one tells.
    Done(String, Shape, String, bool),
}

fn hash(s: &Shape) -> String {
    let t = brep_tools::write(s);
    format!("#{:016x}", t.bytes().fold(14_695_981_039_346_656_037_u64, |h, q| (h ^ u64::from(q)).wrapping_mul(1_099_511_628_211)))
}

/// The edge of a step: with its other direction where the number is negative, a null one for 0.
fn edge_of(es: &IndexedMapOfShape, i: &Value) -> Edge {
    match i.as_i64().unwrap() {
        0 => Edge::default(),
        i if i < 0 => topods::edge(&es.find_key(-i as usize).reversed()).unwrap(),
        i => topods::edge(es.find_key(i as usize)).unwrap(),
    }
}

/// The steps that use an operation again; `None` when `o` is another one.
fn used_again(m: &mut impl LocalOperation, o: &Value, said: &mut String) -> Option<Result<()>> {
    Some(match o[0].as_str().unwrap() {
        "build" => m.build().map(|()| {
            if m.is_done() || m.damaged_shape().is_some() {
                *said += "+";
            }
        }),
        "reset" => m.reset(),
        "contour" => {
            let i = o[2].as_i64().unwrap() as i32;
            if m.nb_contours() >= i { m.reset_contour(i) } else { Ok(()) }
        }
        "simulate" => (1..=m.nb_contours()).try_for_each(|j| {
            m.simulate(j)?;
            *said += &format!("{}.", m.nb_surf(j)?);
            Ok(())
        }),
        _ => return None,
    })
}

/// What the operation says about its contours.
fn contours(m: &impl LocalOperation, more: impl Fn(i32) -> Result<String>) -> Result<String> {
    let mut told = String::new();
    for j in 1..=m.nb_contours() {
        let (c, t) = (m.closed(j)?, m.closed_and_tangent(j)?);
        told += &format!("{}{}{}{} ", m.nb_edges(j)?, if c { "c" } else { "" }, if t { "t" } else { "" }, more(j)?);
    }
    Ok(told)
}

fn finish(m: &mut impl LocalOperation, s: &Shape, told: String, bad: Option<Shape>) -> Result<Answer> {
    let made = match m.damaged_shape() {
        Some(d) => d.clone(),
        None if m.is_done() => m.shape()?,
        None => return Ok(Answer::NotDone(told, bad)),
    };
    let (mut all, mut of_made) = (IndexedMapOfShape::new(), IndexedMapOfShape::new());
    top_exp::map_shapes_all(s, &mut all, true, true);
    top_exp::map_shapes_all(&made, &mut of_made, true, true);
    let list = |l: &[Shape]| format!("[{}]", l.iter().map(|x| format!("{},", of_made.find_index(x))).collect::<String>());
    let mut history = String::new();
    for i in 1..=all.extent() {
        let x = all.find_key(i);
        history += &format!("{}{}{}", list(&m.generated(x)?), list(&m.modified(x)), if m.is_deleted(x) { "x" } else { "o" });
    }
    Ok(Answer::Done(told, made, history, !m.is_done()))
}

fn chamfer(s: &Shape, c: &Value, repaired: bool) -> Result<Answer> {
    let (es, fs) = (map(s, ShapeEnum::Edge), map(s, ShapeEnum::Face));
    let mut m = MakeChamfer::new(s);
    m.base_mut().repair(repaired);
    m.set_mode([ChamfMode::ClassicChamfer, ChamfMode::ConstThroatChamfer, ChamfMode::ConstThroatWithPenetrationChamfer][c[1].as_u64().unwrap() as usize]);
    let mut said = String::new();
    for (i, o) in c[3].as_array().unwrap().iter().enumerate() {
        let e = edge_of(&es, &o[1]);
        if let Some(r) = used_again(&mut m, o, &mut said) {
            if r.is_err() {
                return Ok(Answer::AddThrows(i));
            }
            continue;
        }
        let face = || -> Face { topods::face(fs.find_key(o[2].as_u64().unwrap() as usize)).unwrap() };
        let v = occt_testkit::fs(&o[3]);
        let r = match o[0].as_str().unwrap() {
            "d" => m.add_dist(v[0], &e),
            "dd" => m.add_dists(v[0], v[1], &e, &face()),
            "da" => m.add_da(v[0], v[1], &e, &face()),
            "cremove" => {
                m.remove(&e);
                Ok(())
            }
            o => panic!("{o}"),
        };
        if r.is_err() {
            return Ok(Answer::AddThrows(i));
        }
    }
    m.build()?;
    let told = said + &contours(&m, |_| Ok(String::new()))?;
    finish(&mut m, s, told, None)
}

fn fillet(s: &Shape, c: &Value, repaired: bool) -> Result<Answer> {
    let (es, vs) = (map(s, ShapeEnum::Edge), map(s, ShapeEnum::Vertex));
    let mut m = MakeFillet::new(s, [FilletShape::Rational, FilletShape::QuasiAngular, FilletShape::Polynomial][c[1].as_u64().unwrap() as usize]);
    m.base_mut().repair(repaired);
    match c[2].as_u64().unwrap() {
        0 => {}
        1 => m.set_continuity(occt_geom::Shape::C0, 0.01),
        _ => m.set_continuity(occt_geom::Shape::C2, 0.01),
    }
    let mut said = String::new();
    for (i, o) in c[3].as_array().unwrap().iter().enumerate() {
        let e = edge_of(&es, &o[1]);
        if let Some(r) = used_again(&mut m, o, &mut said) {
            if r.is_err() {
                return Ok(Answer::AddThrows(i));
            }
            continue;
        }
        let v = occt_testkit::fs(&o[3]);
        let ic = m.contour(&e);
        let r = match o[0].as_str().unwrap() {
            "r" => m.add_radius(v[0], &e),
            "rr" => m.add_radii(v[0], v[1], &e),
            "ur" => m.add_u_and_r(&v.chunks(2).map(|p| Pnt2d::new(p[0], p[1])).collect::<Vec<_>>(), &e),
            "vertex" | "edge" | "remove" if ic == 0 => Ok(()),
            "vertex" => m.set_radius_on_vertex(v[0], ic, &topods::vertex(vs.find_key(o[2].as_u64().unwrap() as usize)).unwrap()),
            "edge" => m.set_radius_on_edge(v[0], ic, &e),
            "remove" => {
                m.remove(&e);
                Ok(())
            }
            o => panic!("{o}"),
        };
        if r.is_err() {
            return Ok(Answer::AddThrows(i));
        }
    }
    m.build()?;
    let mut told = said + &contours(&m, |j| Ok(format!("/{}/{}", m.nb_computed_surfaces(j), m.stripe_status(j)? as i32)))?;
    told += "f";
    for j in 1..=m.nb_faulty_contours() {
        told += &format!("{},", m.faulty_contour(j));
    }
    told += &format!("v{}", m.nb_faulty_vertices());
    let bad = if m.has_result() { Some(m.bad_shape()?) } else { None };
    finish(&mut m, s, told, bad)
}

fn call(brep: &Value, c: &Value, repaired: bool) -> std::result::Result<Answer, String> {
    let s = read(brep);
    let r = catch_unwind(AssertUnwindSafe(|| if c[0] == 1 { chamfer(&s, c, repaired) } else { fillet(&s, c, repaired) }));
    match r {
        Ok(Ok(a)) => Ok(a),
        Ok(Err(e)) => Ok(Answer::Throws(e.to_string())),
        Err(p) => Err(p.downcast_ref::<String>().cloned().or_else(|| p.downcast_ref::<&str>().map(|s| (*s).to_string())).unwrap_or_default()),
    }
}

fn is_sound(s: &Shape) -> bool {
    Analyzer::new(s, true).is_ok_and(|a| a.is_valid(s).unwrap_or(false))
}

fn sizes(s: &Shape) -> [f64; 2] {
    let of = |p: occt_gprop::Result<occt_gprop::GProps>| p.map_or(f64::NAN, |p| p.mass());
    [of(brep_gprop::volume_properties(s, false, false)), of(brep_gprop::surface_properties(s, false))]
}

/// The volume with a bound for its error: the plain one is far off beside faces that are splines.
fn fine_volume(s: &Shape) -> f64 {
    brep_gprop::volume_properties_eps(s, 1.0e-8, false, false).map_or(f64::NAN, |p| p.0.mass())
}

/// What came out of one call, and the way it differs: "same", or a word for the difference.
struct Line {
    verdict: &'static str,
    repaired: &'static str,
    text: Value,
}

fn compare(b: &Value, i: usize, c: &Value) -> Line {
    let theirs = &c[5][0];
    let name = theirs.as_str().or_else(|| theirs[0].as_str()).unwrap();
    let sound = name == "done" && theirs[5] == 1;
    let start = Instant::now();
    let ours = call(&b["brep"], c, false);
    let took = start.elapsed().as_secs_f64();
    let mut note = json!("");
    if let (Ok(folder), Ok(Answer::Done(_, s, _, _))) = (std::env::var("KEEP"), &ours) {
        std::fs::write(format!("{folder}/{}.brep", b["n"]), b["brep"].as_str().unwrap()).unwrap();
        std::fs::write(format!("{folder}/{}-{i}.brep", b["n"]), brep_tools::write(s)).unwrap();
    }
    let verdict = match (&ours, name) {
        (Err(p), _) => {
            note = json!(p);
            "panic"
        }
        (_, "crash" | "hangs") => "no answer of OCCT",
        (Ok(Answer::AddThrows(j)), "add throws") if theirs[1] == *j => "same",
        (Ok(Answer::Throws(_)), "throw") => "same",
        (Ok(Answer::NotDone(told, bad)), "not done") => {
            let bad = bad.as_ref().map_or(String::new(), hash);
            if theirs[1] != *told {
                note = json!([told, theirs[1]]);
                "other words"
            } else if theirs[2] == bad {
                "same"
            } else {
                "other part of a result"
            }
        }
        (Ok(Answer::Done(told, s, history, _)), "done") => {
            let [v, a] = sizes(s);
            let near = |x: f64, y: &Value| y.as_f64().is_some_and(|y| (x - y).abs() <= 1.0e-9 * y.abs().max(1.0e-9));
            note = json!([told, theirs[1], v, theirs[3], a, theirs[4], is_sound(s)]);
            if theirs[1] != *told {
                "other words"
            } else if theirs[2] == hash(s) {
                if theirs[6] == *history { "same" } else { "other history" }
            } else if near(v, &theirs[3]) && near(a, &theirs[4]) {
                "other text"
            } else if sound {
                "other shape"
            } else {
                "other damaged shape"
            }
        }
        (Ok(a), _) => {
            let what = match a {
                Answer::AddThrows(j) => format!("add throws {j}"),
                Answer::Throws(e) => format!("throws {e}"),
                Answer::NotDone(t, _) => format!("not done {t}"),
                Answer::Done(t, s, _, _) => format!("done {t} {:?} {}", sizes(s), is_sound(s)),
            };
            note = json!([what, theirs]);
            if sound { "refused, sound in OCCT" } else { "other end" }
        }
    };
    let start = Instant::now();
    let better = call(&b["brep"], c, true);
    let took2 = start.elapsed().as_secs_f64();
    if let (Ok(folder), Ok(Answer::Done(_, s, _, _))) = (std::env::var("KEEP"), &better) {
        std::fs::write(format!("{folder}/{}-{i}r.brep", b["n"]), brep_tools::write(s)).unwrap();
    }
    let right = c[4][0].as_f64().filter(|r| *r > 0.0);
    let tol = c[4][1].as_f64().unwrap_or(0.0);
    let mut volume = Value::Null;
    let plain = match (&ours, right) {
        (Ok(Answer::Done(_, s, _, _)), Some(_)) => json!(fine_volume(s)),
        _ => Value::Null,
    };
    let repaired = match &better {
        Err(p) => {
            note = json!([note, p]);
            "panic"
        }
        Ok(Answer::Done(_, s, _, refused)) => {
            let v = if right.is_some() { fine_volume(s) } else { sizes(s)[0] };
            volume = json!(v);
            match (is_sound(s), right) {
                (true, _) if *refused => "crossed",
                (true, Some(r)) if (v - r).abs() > tol => "wrong",
                (true, Some(_)) => "right",
                (true, None) => "sound",
                (false, _) => "damaged",
            }
        }
        Ok(a) => {
            note = json!([note, match a {
                Answer::AddThrows(j) => format!("add throws {j}"),
                Answer::Throws(e) => format!("throws {e}"),
                Answer::NotDone(t, _) => format!("not done {t}"),
                Answer::Done(..) => String::new(),
            }]);
            "refused"
        }
    };
    Line { verdict, repaired, text: json!([b["n"], i, b["name"], c[0], c[1], c[2], verdict, repaired, name, theirs[5], right, volume, theirs[3], took, took2, note, c[3], tol, plain]) }
}

fn run(name: &str, bodies: Option<&[u64]>) -> Vec<Line> {
    let cases = match std::env::var("FILE") {
        Ok(f) => serde_json::from_str::<Value>(&std::fs::read_to_string(f).unwrap()).unwrap()["cases"].as_array().unwrap().clone(),
        Err(_) => occt_testkit::golden(name),
    };
    let env = |k: &str| std::env::var(k).ok().map(|n| n.parse::<u64>().unwrap());
    let (only, one) = (env("ONLY"), env("CALL"));
    let mut jobs = vec![];
    for b in cases.iter().filter(|b| bodies.is_none_or(|l| b["n"].as_u64().is_some_and(|n| l.contains(&n)))) {
        for i in 0..b["calls"].as_array().unwrap().len() {
            if only.is_none_or(|o| b["n"] == o) && one.is_none_or(|o| o == i as u64) {
                jobs.push(json!([b["n"], i]));
            }
        }
    }
    let find = |n: &Value| cases.iter().find(|b| b["n"] == *n).unwrap();
    let out = std::env::var("OUT").ok().map(|f| std::sync::Mutex::new(std::fs::File::create(f).unwrap()));
    side_by_side(&jobs, |j| {
        let (b, i) = (find(&j[0]), j[1].as_u64().unwrap() as usize);
        let l = compare(b, i, &b["calls"][i]);
        if let Some(f) = &out {
            use std::io::Write;
            writeln!(f.lock().unwrap(), "{}", l.text).unwrap();
        }
        l
    })
}

/// How many calls the plain port may end in another way than OCCT: where that throws in the projection of a curve
/// (DEPARTURES.md, `has_seam`), or reads what it never wrote.
fn check(name: &str, known: usize) {
    let lines = run(name, None);
    let list = |bad: &dyn Fn(&Line) -> bool| lines.iter().filter(|l| bad(l)).map(|l| l.text.to_string()).collect::<Vec<_>>();
    let other = list(&|l| !matches!(l.verdict, "same" | "other text" | "no answer of OCCT"));
    let wrong = list(&|l| l.verdict == "panic" || matches!(l.repaired, "panic" | "wrong"));
    println!("{name}: {} calls, {} end otherwise\n  {}", lines.len(), other.len(), other.join("\n  "));
    assert!(wrong.is_empty(), "{} panics or wrong volumes:\n  {}", wrong.len(), wrong.join("\n  "));
    assert!(other.len() <= known, "{} end otherwise, at most {known} are known", other.len());
}

#[test]
#[ignore = "needs OCCT_GOLDENS"]
fn hard_bodies_in_all_ways() {
    check("fchk_calls", 10);
}

/// The same on machine parts of `oracle/fchk2_calls.cpp`.
#[test]
#[ignore = "needs OCCT_GOLDENS"]
fn machine_parts_in_all_ways() {
    check("fchk2_calls", 1);
}

/// A chamfer on the edge between a plane and a cone that meet at 75 degrees, 4 mm along the one and 0.966 mm along the
/// other. Where one distance times the cosine of that angle is longer than the other distance, OCCT makes the chamfer as if
/// it were not.
#[test]
#[ignore = "needs OCCT_GOLDENS"]
fn a_chamfer_by_two_distances_on_a_cone() {
    let l = run("fchk2_calls", Some(&[1144])).swap_remove(19);
    assert!(l.repaired == "right", "{}", l.text);
}

/// Calls that OCCT and the plain port make sound, on these bodies: the operation as it is given out must make them, too.
fn made_in_spite_of_the_repairs(bodies: &[u64]) {
    all_made("fchk_lost", bodies);
}

fn all_made(name: &str, bodies: &[u64]) {
    let lost: Vec<String> = run(name, Some(bodies))
        .iter()
        .inspect(|l| assert!(l.verdict == "same" && l.text[9] == 1, "{}", l.text))
        .filter(|l| !matches!(l.repaired, "sound" | "right"))
        .map(|l| l.text.to_string())
        .collect();
    assert!(lost.is_empty(), "{} lost:\n  {}", lost.len(), lost.join("\n  "));
}

/// The steps are small beside the length of the contour, but the walk ends at the next face after a few of them. The last
/// ones are parts of 110 and 190 mm with rounds of 1 and 1.5 mm.
#[test]
fn fillets_that_need_a_few_small_steps() {
    made_in_spite_of_the_repairs(&[653, 1495, 300_037, 300_044]);
}

/// Chamfers of 0.2 to 2 mm along the rims of an engraved letter and of two holes with a spline as outline, whose radius is
/// larger than the chamfer everywhere. The guide must not bend sharper than the edge: that of OCCT goes through 101
/// points of the outline of a hole, and two edges of the letter meet at an angle of 1.7 degrees.
#[test]
fn chamfers_along_rims_whose_curvature_jumps() {
    made_in_spite_of_the_repairs(&[442, 100_446, 100_608]);
}

/// A ring with the radii 104.5 and 33.25 mm, cut by a plane: a chamfer of 0.2 mm on the rim. Its line on the ring crosses the
/// seam 0.06 mm beside the end of that, and has to end there.
#[test]
fn a_chamfer_on_a_cut_ring() {
    made_in_spite_of_the_repairs(&[300_123]);
}

/// A rod of 2.7 mm that ends beside the axis of another one of 4 mm, with fillets of 0.5 to 1.3 mm where they meet, and a
/// smaller one with fillets of 0.04 and 0.06 mm. The surface has to be cut finer than 1e-4 mm at its end: a longer piece there
/// has weights near 0, and the spline surface refuses them.
#[test]
fn fillets_between_rods_that_end_in_each_other() {
    all_made("fchk2_lost", &[3217, 3382]);
}

/// Chamfers of 0.05 to 0.8 mm on edges that come out of a boolean as splines: a half disk with a round groove, and a loft that is
/// cut off. The edges bend with 1.8 mm and more. One of them lies on the seam of a ring that the face uses once (1345), and
/// at the corners of the loft edges go on in each other (9463).
#[test]
fn chamfers_on_spline_edges_of_booleans() {
    all_made("fchk2_lost", &[1345, 9463]);
}

/// Chamfers of 0.2 mm on all edges of a loft whose rims go on in each other at the corners. The lines of two chamfers on the
/// top run in one direction there, and roundings decide where the intersection sees them cross.
#[test]
fn chamfers_of_rims_that_go_on_in_each_other() {
    all_made("fchk2_rims", &[20353]);
}

/// Chamfers on all edges of a raised letter O on a rod of 12.5 mm, by 0.5 mm where the edges bend with 4.8 mm and more, and
/// on all edges of three lofts.
#[test]
#[ignore = "needs OCCT_GOLDENS"]
fn chamfers_on_all_edges_of_lofts_and_letters() {
    let of = |n: u64, call: u64| run("fchk2_calls", Some(&[n])).swap_remove(call as usize);
    let lost: Vec<String> = [(1163, 1), (1163, 3), (1348, 1), (1348, 3), (9088, 3), (9148, 1)]
        .iter()
        .map(|&(n, call)| of(n, call))
        .inspect(|l| assert!(l.verdict == "same" && l.text[9] == 1, "{}", l.text))
        .filter(|l| l.repaired != "sound")
        .map(|l| l.text.to_string())
        .collect();
    assert!(lost.is_empty(), "{} lost:\n  {}", lost.len(), lost.join("\n  "));
}

/// Chamfers of 0.5 mm on all edges of a rod with another one across. A corner needs the last sections of a walk that ends
/// in the middle of a face.
#[test]
fn chamfers_that_meet_at_the_end_of_a_rod() {
    all_made("fchk2_lost", &[9202]);
}

/// Rounds of the three edges at the tip of the hole in a letter A that stands on a rod. The seam of the rod begins at that
/// tip, and the round of the hollow edge fills the tip, so the seam gets longer. On the same body with one face where the
/// seam parts two, the corner is one between three faces, and the rounds change the volume by as much. OCCT gives the
/// corner up, or it makes a border that crosses itself and takes 1 to 19 mm3 away.
#[test]
fn a_corner_where_a_seam_begins() {
    let bodies = occt_testkit::golden("fchk2_lost");
    let fresh = || read(&bodies.iter().find(|b| b["n"] == 3383).unwrap()["brep"]);
    let s = fresh();
    // It changes the edges of the body that it is given.
    let mut unifier = UnifySameDomain::from_shape(fresh(), true, true, false);
    unifier.build().unwrap();
    let whole = unifier.shape().clone();
    let (es, of_whole) = (map(&s, ShapeEnum::Edge), map(&whole, ShapeEnum::Edge));
    let middle = |e: &Shape| {
        let (c, from, to) = brep_tool::curve_transformed(&topods::edge(e).unwrap()).unwrap();
        c.unwrap().value(0.5 * (from + to)).unwrap()
    };
    let same = |i: usize| of_whole.iter().find(|e| middle(e).distance(&middle(es.find_key(i))) < 1.0e-6).unwrap().clone();
    let change = |s: &Shape, edges: [Shape; 3], radii: [f64; 3]| {
        let mut m = MakeFillet::new(s, FilletShape::Rational);
        for (e, r) in edges.iter().zip(radii) {
            m.add_radius(r, &topods::edge(e).unwrap()).unwrap();
        }
        m.build().unwrap();
        let made = m.shape().unwrap();
        assert!(is_sound(&made), "{radii:?}");
        fine_volume(&made) - fine_volume(s)
    };
    // The two edges round the tip, and the hollow one.
    for radii in [[0.05; 3], [0.1; 3], [0.2, 0.3, 0.5], [0.4; 3], [0.5, 0.5, 0.2], [0.8; 3]] {
        let with_seam = change(&s, [31, 35, 38].map(|i| es.find_key(i).clone()), radii);
        let without = change(&whole, [31, 35, 38].map(same), radii);
        // Both corners are surfaces that only the borders fix, and OCCT makes them in different ways. The volumes of the
        // bodies are 3e-4 mm3 near.
        let size = radii.iter().fold(0.0, |a: f64, r| a.max(*r)).powi(3);
        assert!((with_seam - without).abs() < 0.5 * size + 1.0e-3, "{radii:?}: {with_seam} instead of {without}");
    }
}

/// Rounds and chamfers of one to three edges whose surfaces cross, or run into another part of the body. `BRepCheck` finds
/// nothing wrong, but the volume changes by 3 mm3 to three quarters of the body, and each edge alone by far less.
#[test]
fn bodies_whose_surfaces_cross_are_refused() {
    let made = run("fchk2_crossed", None);
    assert!(made.len() == 5);
    for l in made {
        assert!(l.verdict == "same" && l.text[9] == 1 && l.repaired == "crossed", "{}", l.text);
    }
}

/// Corners where the sum of the normals of the faces does not tell on which side of the new face the body lies. In the first
/// body OCCT turns that face round. It lies between rounds of three edges with right angles, one of them hollow; the
/// other has a vertex between opposite faces.
#[test]
fn corners_whose_normals_do_not_tell_the_side() {
    let made = run("fchk_corners", None);
    assert!(made.len() == 2 && made.iter().all(|l| l.repaired == "sound"), "{} {}", made[0].text, made[1].text);
    let before = sizes(&read(&occt_testkit::golden("fchk_corners")[0]["brep"]))[0];
    // The mean square of the radius along the edges: from 0.6 to 0.3, from 0.6 to 1.2, and by the points of a law.
    let mean = |a: f64, b: f64| (a * a + a * b + b * b) / 3.0;
    let (long, short) = (11.106_38, 2.249_03);
    let rounds = long * mean(0.6, 0.3) - short * mean(0.6, 1.2) + long * (0.6 * mean(0.1, 0.3) + 0.4 * mean(0.3, 0.5));
    let right = before - (1.0 - std::f64::consts::PI / 4.0) * rounds;
    let volume = made[0].text[11].as_f64().unwrap();
    assert!((volume - right).abs() < 0.005, "{volume} instead of {right}, {before} before");
}

/// Fillets that run into a face without an end: their lines go faster and faster there.
#[test]
fn fillets_with_surfaces_of_many_pieces() {
    made_in_spite_of_the_repairs(&[1084, 300_170]);
}

/// Sizes that no fillet can have, and shapes that are no solid: an error or a refusal, no panic and no endless call.
#[test]
#[ignore = "needs OCCT_GOLDENS"]
fn sizes_out_of_all_bounds() {
    let cases = match std::env::var("FILE") {
        Ok(f) => serde_json::from_str::<Value>(&std::fs::read_to_string(f).unwrap()).unwrap()["cases"].as_array().unwrap().clone(),
        Err(_) => occt_testkit::golden("fchk_calls"),
    };
    let bad: Vec<Vec<String>> = side_by_side(&cases, |b| {
        let s = read(&b["brep"]);
        let mut bad = vec![];
        let es = map(&s, ShapeEnum::Edge);
        let faces = map(&s, ShapeEnum::Face);
        let whole: Vec<usize> = (1..=es.extent()).collect();
        for size in [0.0, -1.0, 1.0e-9, 1.0e-6, 1.0e-4, 50.0, 1.0e4, 1.0e9, 1.0e300, f64::NAN, f64::INFINITY] {
            for edges in [&whole[..], &whole[..1], &whole[whole.len() - 1..]] {
                for chamfer in [false, true] {
                    let start = Instant::now();
                    let r = catch_unwind(AssertUnwindSafe(|| -> Result<bool> {
                        let edge = |i: &usize| topods::edge(es.find_key(*i)).unwrap();
                        if chamfer {
                            let mut m = MakeChamfer::new(&s);
                            for i in edges {
                                m.add_dist(size, &edge(i))?;
                            }
                            m.build()?;
                            Ok(m.is_done())
                        } else {
                            let mut m = MakeFillet::new(&s, FilletShape::Rational);
                            for i in edges {
                                m.add_radius(size, &edge(i))?;
                            }
                            m.build()?;
                            Ok(m.is_done())
                        }
                    }));
                    let what = format!("{} {} size {size} edges {} chamfer {chamfer}", b["n"], b["name"], edges.len());
                    if r.is_err() {
                        bad.push(format!("{what}: panic"));
                    }
                    if start.elapsed().as_secs() > 120 {
                        bad.push(format!("{what}: {:?}", start.elapsed()));
                    }
                }
            }
        }
        // A face, a shell, a wire and an edge alone; an edge of another body.
        let stranger = occt_prim::api::MakeBox::new(1.0, 2.0, 3.0).solid().unwrap().as_shape().clone();
        for part in [faces.find_key(1).clone(), es.find_key(1).clone(), Shape::default(), map(&s, ShapeEnum::Shell).iter().next().cloned().unwrap_or_default()] {
            for from in [&part, &s, &stranger] {
                for e in map(from, ShapeEnum::Edge).iter().take(12) {
                    let r = catch_unwind(AssertUnwindSafe(|| {
                        let e = topods::edge(e).unwrap();
                        let mut m = MakeFillet::new(&part, FilletShape::Rational);
                        let _ = m.add_radius(0.3, &e).and_then(|()| m.build());
                        let mut m = MakeChamfer::new(&part);
                        let _ = m.add_dist(0.3, &e).and_then(|()| m.build());
                    }));
                    if r.is_err() {
                        bad.push(format!("{} {}: a part of it panics", b["n"], b["name"]));
                    }
                }
            }
        }
        bad
    });
    let bad: Vec<String> = bad.into_iter().flatten().collect();
    assert!(bad.is_empty(), "{}\n{}", bad.len(), bad.join("\n"));
}
