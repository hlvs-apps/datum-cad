// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! Random sweeps, lofts, drafts and evolved shapes against `oracle/check_sweeps.cpp`.
//!
//! `CHECK_SWEEPS=<file>` compares the answers of that file instead of the stored ones.
#![allow(dead_code, clippy::duplicate_mod)] // each of the tests taken in brings what they share

#[path = "common/mod.rs"]
mod common;
#[path = "draft.rs"]
mod draft;
#[path = "evolved.rs"]
mod evolved;
#[path = "pipe.rs"]
mod pipe;
#[path = "pipeshell.rs"]
mod pipeshell;
#[path = "ruled.rs"]
mod ruled;
#[path = "thrusections.rs"]
mod thrusections;

use serde_json::Value;
use std::collections::BTreeMap;
use std::panic::{catch_unwind, AssertUnwindSafe};
use std::sync::atomic::{AtomicUsize, Ordering};
use std::sync::Mutex;
use std::time::Instant;

/// What came out of one case: how many shapes had OCCT's text, how many were the same but for the order or the last
/// digits, and what is wrong.
#[derive(Default)]
struct Outcome {
    text: usize,
    order: usize,
    within: usize,
    unchecked: usize,
    bad: Vec<String>,
    seconds: f64,
}

macro_rules! judged {
    ($module:ident, $c:expr, $($more:expr)?) => {{
        let mut t = $module::common::Tally::default();
        let r = catch_unwind(AssertUnwindSafe(|| $module::run($c, $($more,)? &mut t).map_err(|e| e.to_string())));
        (r, Outcome { text: t.text, order: t.identical, within: t.within, unchecked: t.unchecked, bad: t.bad, seconds: 0. })
    }};
}

fn judge(kind: &str, c: &Value) -> Outcome {
    let start = Instant::now();
    let name = c["name"].as_str().unwrap();
    let (r, mut out) = match kind {
        "pipeshell" | "corner" | "support" | "datum" => judged!(pipeshell, c,),
        "loft" => judged!(thrusections, c,),
        "pipe" => judged!(pipe, c,),
        "draft" => judged!(draft, c,),
        "ruled" => judged!(ruled, c,),
        _ => judged!(evolved, c, kind == "volume"),
    };
    let refused = c.get("error").and_then(Value::as_str).or((c["done"].as_bool() == Some(false)).then_some("not done"));
    match (r, refused) {
        (Err(p), _) => {
            let why = p.downcast_ref::<String>().cloned().or(p.downcast_ref::<&str>().map(|s| s.to_string())).unwrap_or_default();
            out.bad.push(format!("{name} PANIC: {why}; OCCT: {refused:?}"));
        }
        (Ok(Err(e)), None) => out.bad.push(format!("{name} REFUSED: {e}")),
        (Ok(Err(e)), Some(w)) if e.contains("NotImplemented") => out.bad.push(format!("{name} MISSING: {e}; OCCT: {w}")),
        (Ok(Ok(())), Some(w)) if c["done"].as_bool() != Some(false) => out.bad.push(format!("{name} ANSWERED: OCCT raises {w}")),
        _ => {}
    }
    out.seconds = start.elapsed().as_secs_f64();
    out
}

fn compare(cases: &[Value], kind: &str) -> usize {
    let (next, all) = (AtomicUsize::new(0), Mutex::new(BTreeMap::new()));
    std::thread::scope(|s| {
        for _ in 0..8 {
            s.spawn(|| {
                while let Some(c) = cases.get(next.fetch_add(1, Ordering::Relaxed)) {
                    let name = c["name"].as_str().unwrap();
                    if common::selected(name) {
                        let r = judge(kind, c);
                        all.lock().unwrap().insert(name.to_string(), r);
                    }
                }
            });
        }
    });
    let all = all.into_inner().unwrap();
    let sum = |f: fn(&Outcome) -> usize| all.values().map(f).sum::<usize>();
    for (name, r) in &all {
        r.bad.iter().for_each(|b| println!("BAD {b}"));
        if r.seconds > 20. {
            println!("SLOW {name}: {:.0} s", r.seconds);
        }
    }
    let bad = all.values().filter(|r| !r.bad.is_empty()).count();
    println!(
        "{kind}: {} cases, {bad} bad; shapes: {} the same text, {} but for the order, {} nearly, {} not checked for validity",
        all.len(),
        sum(|r| r.text),
        sum(|r| r.order),
        sum(|r| r.within),
        sum(|r| r.unchecked)
    );
    bad
}

#[test]
#[ignore = "needs CHECK_SWEEPS"]
fn a_file() {
    let text = std::fs::read_to_string(std::env::var("CHECK_SWEEPS").expect("CHECK_SWEEPS")).unwrap();
    let v: Value = serde_json::from_str(&text).unwrap();
    let kind = v["oracle"].as_str().unwrap().trim_start_matches("check_sweeps_").to_string();
    assert_eq!(compare(v["cases"].as_array().unwrap(), &kind), 0);
}

fn stored(kind: &str) {
    assert_eq!(compare(&occt_testkit::golden(&format!("check_sweeps_{kind}")), kind), 0);
}

/// Arcs, helices, rings, rails and loops as datum builds them, with other profiles and sizes.
#[test]
#[ignore = "needs OCCT_GOLDENS"]
fn random_calls_of_datum() {
    stored("datum");
}

#[test]
#[ignore = "needs OCCT_GOLDENS"]
fn random_lofts() {
    stored("loft");
}

#[test]
#[ignore = "needs OCCT_GOLDENS"]
fn random_pipes() {
    stored("pipe");
}

/// Paths on cylinders, cones, balls, rings and planes, the section upright to the face.
#[test]
#[ignore = "needs OCCT_GOLDENS"]
fn random_paths_on_faces() {
    stored("support");
}

#[test]
#[ignore = "needs OCCT_GOLDENS"]
fn random_pipe_shells() {
    stored("pipeshell");
}

/// Single and double bends with right and round corners. The surfaces go on beyond the corner and are cut there.
#[test]
#[ignore = "needs OCCT_GOLDENS"]
fn random_corners() {
    stored("corner");
}

#[test]
#[ignore = "needs OCCT_GOLDENS"]
fn closed_paths_with_an_open_guide() {
    assert_eq!(compare(&occt_testkit::golden("check_sweeps_closed_guide"), "pipeshell"), 0);
}

/// Wires as modelled parts have them, from `oracle/check_sweeps_solids.cpp`; `but` are the cases that cannot be compared.
fn of_parts(name: &str, kind: &str, but: &[&str]) {
    let mut cases = occt_testkit::golden(&format!("check_sweeps_solids_{name}"));
    let all = cases.len();
    cases.retain(|c| !but.contains(&c["name"].as_str().unwrap()));
    assert_eq!(cases.len() + but.len(), all, "a name that is not there");
    assert_eq!(compare(&cases, kind), 0);
}

/// Cut out of solids, offset, rational, in many pieces or not in order; paths along rims and crossings.
#[test]
#[ignore = "needs OCCT_GOLDENS"]
fn outlines_and_paths_of_parts() {
    of_parts("pipeshell", "pipeshell", &[]);
    of_parts("pipe", "pipe", &[]);
    of_parts("loft", "loft", &[]);
    of_parts("ruled", "ruled", &[]);
    of_parts("draft", "draft", &[]);
}

/// Along the edges of bodies, the section kept to a face.
#[test]
#[ignore = "needs OCCT_GOLDENS"]
fn paths_on_the_edges_of_bodies() {
    // OCCT makes numbers that are none.
    of_parts("support", "support", &["support-1-83-0-2", "support-1-107-0-2", "support-1-116-0-1"]);
}

/// Bends of every angle, also back along the path, and frames that do not follow it.
#[test]
#[ignore = "needs OCCT_GOLDENS"]
fn sharp_corners() {
    // OCCT's answer changes from run to run. Its solid of 2-2 is inside out, see `solids_are_not_inside_out`.
    of_parts("corner", "corner", &["corner-1-64-3", "corner-1-89-4", "corner-1-2-2"]);
}

/// Round paths and sections of lines and arcs: cylinders, cones, balls and rings.
#[test]
#[ignore = "needs OCCT_GOLDENS"]
fn walls_that_have_a_name() {
    // A line begins on the axis: DEPARTURES.md, `build_kpart`.
    of_parts("turned_pipeshell", "pipeshell", &["pipeshell-1-12-part", "pipeshell-1-19-part", "pipeshell-1-95-whole", "pipeshell-1-156-part"]);
    // The same; 62 changes from run to run.
    let on_axis = ["pipe-1-30-part", "pipe-1-33-part", "pipe-1-62-part", "pipe-1-75-whole", "pipe-1-94-part", "pipe-1-158-whole", "pipe-1-174-whole"];
    of_parts("turned_pipe", "pipe", &on_axis);
    // It crosses itself, and OCCT's solid has a negative volume (-2.459 for 2.459).
    of_parts("turned_loft", "loft", &["loft-1-67-3-4"]);
}

/// The same paths and sections, with a law that takes the section to a point at an end or inside.
#[test]
#[ignore = "needs OCCT_GOLDENS"]
fn sections_that_become_points() {
    // OCCT's answer changes from run to run.
    of_parts("pointed_pipeshell", "pipeshell", &["pipeshell-1-60-whole", "pipeshell-1-74-whole"]);
}

// ---- what was wrong once, one test for each kind ---------------------------------------------------------------------

fn faults(kind: &str) -> Vec<Value> {
    occt_testkit::golden("check_sweeps_faults").into_iter().filter(|c| c["fault"] == kind).collect()
}

/// Builds the pipe shell of a case, and its solid. The error, or the shape.
fn built(c: &Value) -> std::result::Result<occt_topo::Shape, String> {
    let i = pipeshell::inputs(c);
    let mut mk = pipeshell::set_up(c, &i).map_err(|e| e.to_string())?;
    mk.build().map_err(|e| e.to_string())?;
    if !mk.is_done() {
        return Err("not done".into());
    }
    let solid = mk.make_solid().map_err(|e| e.to_string())?;
    if solid { Ok(mk.shape().clone()) } else { Err("not solid".into()) }
}

fn told(kind: &str, judge: impl Fn(&Value) -> std::result::Result<(), String>) {
    let cases = faults(kind);
    assert!(!cases.is_empty());
    let bad: Vec<String> = cases
        .iter()
        .filter_map(|c| {
            let r = catch_unwind(AssertUnwindSafe(|| judge(c))).unwrap_or_else(|_| Err("panics".into()));
            r.err().map(|e| format!("{}: {e}", c["name"]))
        })
        .collect();
    bad.iter().for_each(|b| println!("{b}"));
    assert!(bad.is_empty(), "{} of {} wrong", bad.len(), cases.len());
}

/// The shell of the solid is turned so that its inside is in: on a wall that bends within a millionth of its parameter, and
/// where a path goes back along itself and makes the same wall twice. (OCCT turns the last of these inside out: which of two
/// walls in one place comes first is a matter of the last digit there.)
#[test]
fn solids_are_not_inside_out() {
    told("inside out", |c| {
        let volume = occt_gprop::volume_properties(&built(c)?, false, false).map_err(|e| e.to_string())?.mass();
        if volume > 0.0 { Ok(()) } else { Err(format!("volume {volume}")) }
    });
}

/// `SameParameter` of BRepFill_Sweep asks for a curve that is not there. OCCT says then that the curves do not run
/// together, takes the distance for the tolerance, and makes valid solids of these two.
#[test]
fn curves_that_run_together_almost() {
    told("refused", |c| {
        let s = built(c)?;
        let volume = occt_gprop::volume_properties(&s, false, false).map_err(|e| e.to_string())?.mass();
        let right = c["volume"].as_f64().unwrap();
        let faces = pipeshell::common::count(&s, occt_topo::top_abs::ShapeEnum::Face) as u64;
        if (volume - right).abs() > 1e-6 * right || Some(faces) != c["faces"].as_u64() {
            return Err(format!("volume {volume} with {faces} faces, OCCT {right} with {}", c["faces"]));
        }
        Ok(())
    });
}

/// Two sections at the one vertex of a closed path, and round corners whose edges the booleans do not know.
#[test]
fn pipe_shells_that_panic() {
    told("panic", |c| {
        let _ = built(c);
        Ok(())
    });
}

/// OCCT raises when it writes down what became of the sections and a vertex is missing (`FindFromKey`).
#[test]
fn broken_sweeps_that_are_done() {
    told("swallowed", |c| {
        let i = pipeshell::inputs(c);
        let mut mk = pipeshell::set_up(c, &i).map_err(|e| e.to_string())?;
        if mk.build().is_err() || !mk.is_done() {
            return Ok(());
        }
        let valid = occt_check::analyzer::Analyzer::new(mk.shape(), true).and_then(|a| a.is_valid(mk.shape()));
        if valid.unwrap_or(false) { Ok(()) } else { Err(format!("done, error on the surface {:e}", mk.error_on_surface())) }
    });
}

/// `StdFail_NotDone_Raise_if` is not in OCCT's release build: it goes on with the points it has.
#[test]
fn evolved_shapes_along_splines() {
    use occt_brepfill::api::{EvolvedOptions, MakeEvolved};
    told("evolved", |c| {
        let yes = |k: &str| c[k].as_bool().unwrap();
        let options = EvolvedOptions { axe_prof: yes("axe"), solid: yes("solid"), ..Default::default() };
        MakeEvolved::new(&common::shape(&c["spine"]), &common::wire(&c["profile"]), &options).map(|_| ()).map_err(|e| e.to_string())
    });
}

/// A smooth closed path of one edge whose open guide leaves the sections turned at its end: no corner is cut there.
#[test]
fn closed_paths_with_a_step_at_the_end() {
    use occt_topo::top_abs::ShapeEnum::{Edge, Face};
    told("closed", |c| {
        let i = pipeshell::inputs(c);
        let mut mk = pipeshell::set_up(c, &i).map_err(|e| e.to_string())?;
        mk.build().map_err(|e| e.to_string())?;
        let got = [(mk.shape(), Face), (mk.first_shape(), Edge)].map(|(s, k)| if s.is_null() { 0 } else { pipeshell::common::count(s, k) as u64 });
        let want = ["faces", "edges_of_first"].map(|k| c[k].as_u64().unwrap());
        if got == want { Ok(()) } else { Err(format!("faces and edges at the start: {got:?}, OCCT {want:?}")) }
    });
}
