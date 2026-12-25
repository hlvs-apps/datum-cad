// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//
// SPDX-License-Identifier: LGPL-2.1-only WITH OCCT-exception-1.0

//! Whole calls of `MakeFillet` and `MakeChamfer` on random parts against `oracle/fillet_designs.cpp`, without the repairs
//! that DEPARTURES.md names: the same shape and the same history. With the repairs a sound shape stays sound.
//!
//! `ONLY=<number>` and `CALL=<number>` pick cases, `KEEP=<folder>` keeps the body and the shape.

#[path = "chfi3d_core/common.rs"]
#[allow(dead_code)]
mod common;

use common::{must_end, read, side_by_side};
use occt_check::Analyzer;
use occt_fillet::{FilletShape, LocalOperation, MakeChamfer, MakeFillet, Result};
use occt_gprop::brep_gprop;
use occt_topo::{brep_tools, top_exp, topods, IndexedMapOfShape, Shape, ShapeEnum};
use serde_json::Value;

/// What a call gives: the shape, also a damaged one, and the history of all shapes of the body, as the oracle writes it.
fn made(m: &mut impl LocalOperation, s: &Shape) -> Result<Option<(Shape, String)>> {
    m.build()?;
    let made = match m.damaged_shape() {
        Some(d) => d.clone(),
        None if m.is_done() => m.shape()?,
        None => return Ok(None),
    };
    let (mut all, mut of_made) = (IndexedMapOfShape::new(), IndexedMapOfShape::new());
    top_exp::map_shapes_all(s, &mut all, true, true);
    top_exp::map_shapes_all(&made, &mut of_made, true, true);
    let list = |l: &[Shape]| format!("[{}]", l.iter().map(|x| format!("{},", of_made.find_index(x))).collect::<String>());
    let mut told = String::new();
    for i in 1..=all.extent() {
        let x = all.find_key(i);
        told += &format!("{}{}{}", list(&m.generated(x)?), list(&m.modified(x)), if m.is_deleted(x) { "x" } else { "o" });
    }
    Ok(Some((made, told)))
}

fn call(brep: &Value, c: &Value, repaired: bool) -> Result<Option<(Shape, String)>> {
    let s = &read(brep);
    let mut es = IndexedMapOfShape::new();
    top_exp::map_shapes(s, ShapeEnum::Edge, &mut es);
    let edges = c[2].as_array().unwrap().iter().map(|i| topods::edge(es.find_key(i.as_f64().unwrap() as usize)).unwrap());
    let size = c[1].as_f64().unwrap();
    if c[0] == 1 {
        let mut m = MakeChamfer::new(s);
        m.base_mut().repair(repaired);
        for e in edges {
            m.add_dist(size, &e)?;
        }
        made(&mut m, s)
    } else {
        let mut m = MakeFillet::new(s, FilletShape::Rational);
        m.base_mut().repair(repaired);
        for e in edges {
            m.add_radius(size, &e)?;
        }
        made(&mut m, s)
    }
}

fn hash(t: &str) -> String {
    format!("#{:016x}", t.bytes().fold(14_695_981_039_346_656_037_u64, |h, q| (h ^ u64::from(q)).wrapping_mul(1_099_511_628_211)))
}

fn is_sound(s: &Shape) -> bool {
    Analyzer::new(s, true).is_ok_and(|a| a.is_valid(s).unwrap_or(false))
}

fn sizes(s: &Shape) -> [f64; 2] {
    let of = |p: occt_gprop::Result<occt_gprop::GProps>| p.map_or(f64::NAN, |p| p.mass());
    [of(brep_gprop::volume_properties(s, false, false)), of(brep_gprop::surface_properties(s, false))]
}

#[derive(Default)]
struct Counts {
    same: usize,
    sound: usize,
    lost: Vec<String>,
    other_text: Vec<String>,
    refused: Vec<String>,
    different: Vec<String>,
    crashes: usize,
}

/// Compares the calls of one body.
fn body(b: &Value, tolerance: f64) -> Counts {
    let env = |k: &str| std::env::var(k).ok().map(|n| n.parse::<u64>().unwrap());
    let mut n = Counts::default();
    if env("ONLY").is_some_and(|o| b["n"] != o) {
        return n;
    }
    for (i, c) in b["calls"].as_array().unwrap().iter().enumerate() {
        if env("CALL").is_some_and(|o| i as u64 != o) {
            continue;
        }
        let what = format!("{} {i} {} {} {}", b["n"], if c[0] == 1 { "chamfer" } else { "fillet" }, c[1], c[2]);
        let theirs = &c[3];
        if theirs == "crash" {
            n.crashes += 1;
            must_end(&what, || drop(call(&b["brep"], c, true)));
            continue;
        }
        let ours = call(&b["brep"], c, false);
        if let Ok(folder) = std::env::var("KEEP") {
            std::fs::write(format!("{folder}/{}.brep", b["n"]), b["brep"].as_str().unwrap()).unwrap();
            if let Ok(Some((s, _))) = &ours {
                std::fs::write(format!("{folder}/{}-{i}.brep", b["n"]), brep_tools::write(s)).unwrap();
            }
        }
        match (ours, theirs[0].as_str().unwrap()) {
            (Err(_), "throw") | (Ok(None), "not done") => n.same += 1,
            // The size does not fit: OCCT makes a damaged body, and here a part of the way there is an error.
            (Err(_) | Ok(None), "done") if theirs[4] == 0 => n.refused.push(what),
            (Err(e), t) => n.different.push(format!("{what}: {e}, OCCT {t}")),
            (Ok(None), t) => n.different.push(format!("{what}: not done, OCCT {t}")),
            (Ok(Some(_)), t @ ("throw" | "not done")) => n.different.push(format!("{what}: made, OCCT {t}")),
            (Ok(Some((s, told))), _) => {
                let (v, a) = (theirs[2].as_f64().unwrap_or(f64::NAN), theirs[3].as_f64().unwrap_or(f64::NAN));
                if theirs[4] == 1 {
                    n.sound += 1;
                    let ours = call(&b["brep"], c, true);
                    if !matches!(ours, Ok(Some((s, _))) if is_sound(&s)) {
                        n.lost.push(what.clone());
                    }
                }
                if theirs[5] != told {
                    n.different.push(format!("{what}: another history"));
                } else if theirs[1] == hash(&brep_tools::write(&s)) {
                    n.same += 1;
                } else {
                    let [v2, a2] = sizes(&s);
                    let line = format!("{what}: {v2} {a2}, OCCT {v} {a}");
                    if (v - v2).abs() < tolerance * v.abs() && (a - a2).abs() < tolerance * a { &mut n.other_text } else { &mut n.different }
                        .push(line);
                }
            }
        }
    }
    n
}

fn run(name: &str, known: usize, tolerance: f64) {
    let mut n = Counts::default();
    for c in side_by_side(&occt_testkit::golden(name), |b| body(b, tolerance)) {
        n.same += c.same;
        n.sound += c.sound;
        n.lost.extend(c.lost);
        n.other_text.extend(c.other_text);
        n.refused.extend(c.refused);
        n.different.extend(c.different);
        n.crashes += c.crashes;
    }
    for (what, l) in [("another text with the same sizes", &n.other_text), ("not done, damaged in OCCT", &n.refused), ("different", &n.different), ("lost by the repairs", &n.lost)] {
        println!("{what}: {}\n  {}", l.len(), l.join("\n  "));
    }
    println!("{name}: {} the same, {} crashes of OCCT; {} sound", n.same, n.crashes, n.sound);
    assert!(n.different.len() <= known, "{} differ, at most {known} are known", n.different.len());
}

#[test]
fn a_few_random_parts() {
    // `sizes` integrates without an error bound. For the chamfer of all 48 edges of the first body it is 2e-8 off the
    // integral with a bound on OCCT's shape and 1e-8 off it on ours; the two shapes agree to 1e-9 in that integral.
    run("fillet_designs_small", 0, 1.0e-7);
}

/// Four calls differ: OCCT cannot project a curve onto a face that is cut out of a cylinder (DEPARTURES.md, `has_seam`), and
/// one of its corners fails there.
#[test]
#[ignore = "needs OCCT_GOLDENS"]
fn random_parts() {
    run("fillet_designs", 4, 1.0e-9);
}
