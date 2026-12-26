// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! `BRepOffset_MakeOffset` from beginning to end against OCCT (`oracle/offset3d_make.cpp`, `offset3d_splits.cpp`,
//! `offset3d_bodies.cpp`). OCCT goes through maps in the order of addresses, so it is built with maps in the order of the
//! port (`oracle/ordered_offset.py`): every result has to be the same text.
//!
//! `OFFSET_ONLY` names a part of the body's name, `^name$` one body; `OFFSET_RUN` the place of one run in its list;
//! `OFFSET_GOLDEN` other answers for `bodies_as_occt`; with `OFFSET_CRASHES` the random bodies are offset too where OCCT
//! crashes or takes long.

use std::collections::BTreeMap;
use std::panic::{catch_unwind, AssertUnwindSafe};

use occt_offset::{JoinType, MakeOffset, OffsetMode, Result};
use occt_testkit::golden;
use occt_topo::{topods, Shape, ShapeEnum};
use serde_json::{json, Value};

use crate::offset3d::{dump, map, read, text, Index, Tally};

/// Runs in which OCCT has another result because of one of the port's departures (DEPARTURES.md).
const ON_PURPOSE: &[(&str, &str, &[usize])] = &[
    // OCCT's box of a part of a ring is too small, and the ring is not intersected (`add_far_torus_points`).
    ("offset3d_bodies_all", "b504", &[28, 30]),
    // OCCT's pcurve of a section on a torus is off by more than 0.001 (`pcurve_through_points`).
    ("offset3d_bodies_all", "b579", &[24]),
    // OCCT's section line is short of a seam (`close_seam_gaps`), and a shell of two faces that is not valid is left.
    ("offset3d_fault_other", "k2_600", &[0]),
    // OCCT's box of a part of a ring is too small here, too. The offset is larger than the wall: nothing is right.
    ("offset3d_second", "s3_31", &[8]),
];

/// Runs that differ (with `OFFSET_RUN` they are compared all the same), because OCCT's own result changes from run to run:
/// the tolerances in `k7_137`, the last digits of a sphere in `k15_10089`, where the port has one of OCCT's two answers.
const DIFFERENT: &[(&str, &str, &[usize])] =
    &[("offset3d_check", "k7_137", &[7]), ("offset3d_check_poles", "k15_10089", &[3])];

fn is_in(list: &[(&str, &str, &[usize])], golden: &str, body: &str, run: usize) -> bool {
    list.iter().any(|(g, n, runs)| *g == golden && *n == body && runs.contains(&run))
}

pub fn run(s: &Shape, r: &Value) -> Result<MakeOffset> {
    let fs = map(s, ShapeEnum::Face);
    let face = |v: &Value| topods::face(&fs[v.as_u64().unwrap() as usize]).unwrap();
    let join = [JoinType::Arc, JoinType::Tangent, JoinType::Intersection][r["j"].as_u64().unwrap() as usize];
    let off = r["o"].as_f64().unwrap();
    let mut m = MakeOffset::new();
    let mode = [OffsetMode::Skin, OffsetMode::Pipe, OffsetMode::RectoVerso][r["mode"].as_u64().unwrap_or(0) as usize];
    let tol = r["tol"].as_f64().unwrap_or(1e-3);
    if let Some(before) = r["before"].as_f64() {
        m.initialize(s, before, 1e-3, OffsetMode::Skin, false, false, JoinType::Arc, false, false);
        let _ = m.make_offset_shape();
    }
    m.initialize(s, off, tol, mode, r["i"] == 1, r["self"] == 1, join, r["t"] == 1, r["r"] == 1);
    if r["k"] == 1 {
        m.allow_linearization(false);
    }
    let closing = r["c"].as_array().unwrap();
    for c in closing {
        m.add_face(&face(c));
    }
    for f in r["f"].as_array().unwrap() {
        m.set_offset_on_face(&face(&f[0]), f[1].as_f64().unwrap());
    }
    if closing.is_empty() {
        m.make_offset_shape()?;
    } else {
        m.make_thick_solid()?;
    }
    Ok(m)
}

/// For each shape of `from` the shapes that `f` gives, as places in `to`, sorted.
fn history(from: &Index, to: &Index, mut f: impl FnMut(&Shape) -> Vec<Shape>) -> Value {
    let lists = from.0.iter().map(|x| {
        let mut v: Vec<i64> = f(x).iter().map(|y| to.of(y)).collect();
        v.sort_unstable();
        v
    });
    json!(lists.collect::<Vec<_>>())
}

pub fn compare(golden_name: &str) {
    let only = std::env::var("OFFSET_ONLY").unwrap_or_default();
    let one: Option<usize> = std::env::var("OFFSET_RUN").ok().and_then(|x| x.parse().ok());
    let with_crashes = std::env::var_os("OFFSET_CRASHES").is_some();
    let mut t = Tally::default();
    let (mut results, mut crashes, mut on_purpose, mut no_direction, mut different) = (0, [0; 3], 0, 0, 0);
    let mut errors = BTreeMap::<String, usize>::new();
    for c in golden(golden_name) {
        let name = c["name"].as_str().unwrap();
        if !format!("^{name}$").contains(&only) {
            continue;
        }
        for (k, r) in c["runs"].as_array().unwrap().iter().enumerate() {
            if one.is_some_and(|o| o != k) {
                continue;
            }
            let mut what = format!("{name} #{k} o{} j{} i{} t{} r{} c{} f{}", r["o"], r["j"], r["i"], r["t"], r["r"], r["c"], r["f"]);
            for key in ["tol", "mode", "self", "before"].into_iter().filter(|key| r.get(key).is_some()) {
                what += &format!(" {key} {}", r[key]);
            }
            // OCCT ended there or was stopped after 4 s of computing: some take the port as long as OCCT, up to minutes.
            let crash = r["e"] == "crash";
            if crash && golden_name.contains("bodies") && !with_crashes {
                crashes[2] += 1;
                continue;
            }
            if is_in(DIFFERENT, golden_name, name, k) && one.is_none() {
                different += 1;
                continue;
            }
            let s = read(&c["in"]);
            let start = std::time::Instant::now();
            let port = catch_unwind(AssertUnwindSafe(|| run(&s, r)));
            if start.elapsed().as_secs() > 2 {
                println!("{what}: {:.1} s", start.elapsed().as_secs_f64());
            }
            let Ok(port) = port else {
                t.check(format!("{what}: panic"), &json!("panic"), &r["e"]);
                continue;
            };
            if crash {
                crashes[usize::from(port.is_ok())] += 1;
                continue;
            }
            if is_in(ON_PURPOSE, golden_name, name, k) {
                on_purpose += 1;
                continue;
            }
            let (mine, why) = match &port {
                Ok(m) => (json!([m.error() as i32, i32::from(m.is_done())]), String::new()),
                Err(e) => (json!("x"), e.to_string()),
            };
            let theirs = if r["e"] == "x" { json!("x") } else { json!([r["e"], r["n"]]) };
            // A face without an offset beside others: OCCT makes its pipes with directions that are not numbers.
            let has_no_direction = why.contains("gp_Dir() - input vector has zero norm") || why.contains("gp_Vec::Normalize() - vector");
            if mine != theirs && has_no_direction {
                no_direction += 1;
                if r["m"][6] == 1 {
                    println!("{what}: {why}, and OCCT has a valid body of the volume {}", r["m"][7]);
                }
                continue;
            }
            t.check(format!("{what}: error {why}"), &mine, &theirs);
            if mine != theirs {
                continue;
            }
            if !why.is_empty() {
                *errors.entry(why).or_default() += 1;
            }
            let Some(mut m) = port.ok().filter(MakeOffset::is_done) else { continue };
            results += 1;
            let shape = m.shape().clone();
            let port = text(&shape);
            let occt = r["s"].as_str().unwrap();
            if port != occt {
                dump(&format!("{name}_{k}"), &port, occt);
                let d = occt_shapediff::compare_texts(occt, &port, &occt_shapediff::Options::default());
                let lines = d.map(|d| d.first(3).iter().map(|d| d.line()).collect::<Vec<_>>());
                t.check(format!("{what}: {lines:?}"), &json!("another text"), &json!("result"));
                continue;
            }
            if shape.is_null() {
                continue;
            }
            let (from, to) = (Index::new(&s), Index::new(&shape));
            let mut failed = false;
            let g = history(&from, &to, |x| {
                m.generated(x).map(<[Shape]>::to_vec).unwrap_or_else(|_| {
                    failed = true;
                    Vec::new()
                })
            });
            t.check(format!("{what} generated"), &if failed { json!("x") } else { g }, &r["g"]);
            t.check(format!("{what} modified"), &history(&from, &to, |x| m.modified(x).to_vec()), &r["h"]);
            let d: Result<Vec<_>> = from.0.iter().map(|x| m.is_deleted(x).map(i32::from)).collect();
            t.check(format!("{what} deleted"), &d.map_or(json!("x"), |d| json!(d)), &r["d"]);
        }
    }
    println!("{golden_name}: {results} results");
    println!("where OCCT crashes the port has {} errors and {} results, {} not run", crashes[0], crashes[1], crashes[2]);
    println!("{different} runs that are known to differ");
    println!("{on_purpose} runs with another result on purpose, {no_direction} with an error where OCCT's directions are no numbers");
    for (e, n) in errors {
        println!("  {n} errors as in OCCT: {e}");
    }
    t.finish(golden_name);
}
