// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
// Copyright (c) 1993-1999 Matra Datavision
// Copyright (c) 1999-2026 Open CASCADE SAS
//
// SPDX-License-Identifier: LGPL-2.1-only WITH OCCT-exception-1.0

//! `ChFi3d_Builder::Compute` against OCCT (`oracle/chfi3d_compute.cpp`): whole fillets on every body, their history and
//! their errors, and the shape that comes out.

use occt_shapediff::{compare, read_text, Options, Verdict};
use occt_topo::brep::tool as bt;
use occt_topo::brep_tools;
use occt_topo::{topods, Edge, Shape, ShapeEnum};
use serde_json::{json, Value};

use super::common::{map, must_end, read, Index, Tally, L};
use crate::chfi3d::{Builder, FilBuilder, FilletShape};
use crate::error::{Error, Result};

/// The edges that have a length.
fn edges(s: &Shape) -> Vec<Edge> {
    let all = map(s, ShapeEnum::Edge);
    all.iter().map(|e| topods::edge(e).unwrap()).filter(|e| !bt::degenerated(e)).collect()
}

/// The numbers of a fillet, and the shape it gives.
fn fillet(brep: &Value, es: &[usize], r: f64) -> Result<(Value, Option<Shape>)> {
    // The tolerances of a body may grow: each fillet takes a new one.
    let s = &read(brep);
    let ix = &Index::new(s);
    let all = edges(s);
    let es: Vec<&Edge> = es.iter().map(|&i| &all[i]).collect();
    let mut o = L::new();
    let mut b = FilBuilder::new(s, FilletShape::Rational, 1.0e-2);
    for e in &es {
        b.add(r, e)?;
    }
    o.i(b.nb_elements());
    if b.nb_elements() == 0 {
        return Ok((o.list(), None));
    }
    b.compute()?;
    made(o, &mut b, s, ix, &es)
}

/// The state of a builder after `Compute`, and the shape it made; `es` are the edges it was given.
pub(crate) fn made(mut o: L, b: &mut Builder, s: &Shape, ix: &Index, es: &[&Edge]) -> Result<(Value, Option<Shape>)> {
    o.b(b.is_done()).b(b.has_result()).i(b.nb_faulty_contours());
    for i in 1..=b.nb_faulty_contours() {
        o.i(b.faulty_contour(i));
    }
    o.i(b.nb_faulty_vertices());
    for i in 1..=b.nb_faulty_vertices() {
        let v = b.faulty_vertex(i)?;
        o.i(ix.of(&v));
    }
    let mut c = L::new();
    for i in 1..=b.nb_elements() {
        let (v, w) = (b.first_vertex(i)?, b.last_vertex(i)?);
        c.i(b.stripe_status(i)? as i32).i(b.nb_computed_surfaces(i)).n(b.length(i)?).i(ix.of(&v)).i(ix.of(&w));
        c.n(b.abscissa(i, &w)?).n(b.relative_abscissa(i, &v)?).b(b.closed(i)?).b(b.closed_and_tangent(i)?);
    }
    for e in es {
        let (i, k) = b.contains_in_spine(e);
        c.i(b.contains(e)).i(i).i(k);
    }
    o.raw(c.list());
    let mut d = L::new();
    let hds = b.hds();
    let ds = hds.ds();
    d.i(ds.nb_surfaces()).i(ds.nb_curves()).i(ds.nb_points()).i(ds.nb_shapes());
    for i in 1..=ds.nb_surfaces() {
        d.n(ds.surface(i).tolerance());
    }
    for i in 1..=ds.nb_curves() {
        let c = ds.curve(i);
        let (f, l) = c.range().unwrap_or((0.0, 0.0));
        d.n(c.tolerance()).b(c.range().is_some()).n(f).n(l);
    }
    for i in 1..=ds.nb_points() {
        let p = ds.point(i)?;
        d.n(p.tolerance()).p(p.point());
    }
    for i in 1..=ds.nb_shapes() {
        d.i(ix.of(&ds.shape(i, true)));
    }
    o.raw(d.list());
    if b.is_done() {
        let mut g = L::new();
        for t in [ShapeEnum::Edge, ShapeEnum::Vertex] {
            for x in map(s, t).iter() {
                g.i(b.generated(x)?.len() as i32);
            }
        }
        o.raw(g.list());
        return Ok((o.list(), Some(b.shape()?.clone())));
    }
    let bad = if b.has_result() { Some(b.bad_shape()?.clone()) } else { None };
    Ok((o.list(), bad))
}

/// How a shape differs from OCCT's: nothing when the texts are the same, or all numbers (OCCT raises the degree of some
/// surfaces of the body in place, which changes the text alone). Of OCCT's text there may be only a hash.
pub(crate) fn differs(port: &Shape, occt: &str) -> Option<String> {
    let text = brep_tools::write(port);
    if let Some(hash) = occt.strip_prefix('#') {
        let h = text.bytes().fold(0xcbf2_9ce4_8422_2325_u64, |h, c| (h ^ u64::from(c)).wrapping_mul(0x100_0000_01b3));
        return (format!("{h:016x}") != hash).then(|| "another text".into());
    }
    if text == occt {
        return None;
    }
    let line = text.lines().zip(occt.lines()).position(|(a, b)| a != b).unwrap_or(0);
    let at = |t: &str| t.lines().nth(line).unwrap_or("").to_string();
    // The text has 15 digits: both sides go through it.
    let r = compare(&read_text(occt).unwrap(), &read_text(&text).unwrap(), &Options::default());
    if r.verdict == Verdict::Identical {
        println!("the same shape as another text, line {line}: {} | OCCT: {}", at(&text), at(occt));
        return None;
    }
    let report = r.text();
    let report = report.lines().skip(3).take(9).collect::<Vec<_>>().join("\n      ");
    Some(format!("{:?}, line {line}: {} | OCCT: {}\n{report}", r.verdict, at(&text), at(occt)))
}

fn run(name: &str, step: usize) {
    let mut t = Tally::default();
    let only = std::env::var("ONLY").unwrap_or_default();
    let mut notes = Vec::new();
    let (mut same_shapes, mut shapes) = (0, 0);
    for c in occt_testkit::golden(name) {
        let body = c["name"].as_str().unwrap();
        if !only.is_empty() && body != only {
            continue;
        }
        let nb = edges(&read(&c["brep"])).len();
        let mut cases: Vec<(String, Vec<usize>, f64)> = Vec::new();
        for i in (0..nb).step_by(if nb > 100 { 29 } else { step }) {
            cases.push((format!("{i} small"), vec![i], 0.5));
            cases.push((format!("{i} large"), vec![i], 2.0));
            if i > 0 {
                cases.push((format!("{} and {i}", i - 1), vec![i - 1, i], 0.7));
            }
        }
        cases.push(("all".into(), (0..nb).collect(), 0.4));
        let theirs = c["fillets"].as_array().unwrap();
        assert_eq!(cases.len(), theirs.len(), "{body}");
        for ((case, es, r), y) in cases.iter().zip(theirs) {
            let what = format!("{body} {case}");
            if y == &json!(["crash"]) || y == &json!(["hangs"]) {
                notes.push(format!("{what}: OCCT {y}"));
                must_end(&what, || drop(fillet(&c["brep"], es, *r)));
                continue;
            }
            let mut y = y.as_array().unwrap().clone();
            let brep = y.pop_if(|b| b.is_string() && b != "throw");
            match fillet(&c["brep"], es, *r) {
                Err(Error::NotImplemented(f)) => notes.push(format!("{what}: not ported: {f}")),
                Err(e) => t.check(|| format!("{what} ({e})"), &json!(["throw"]), &Value::Array(y)),
                Ok((o, shape)) => {
                    t.check(|| what.clone(), &o, &Value::Array(y));
                    if let (Some(shape), Some(brep)) = (shape, brep) {
                        shapes += 1;
                        match differs(&shape, brep.as_str().unwrap()) {
                            None => same_shapes += 1,
                            Some(d) => notes.push(format!("{what}: the shape differs: {d}")),
                        }
                    }
                }
            }
        }
    }
    for n in &notes {
        println!("{n}");
    }
    println!("{name}: {same_shapes} of {shapes} shapes are the same, {} cases without a comparison", notes.len());
    t.finish(name);
    assert_eq!(same_shapes, shapes);
}

#[test]
fn whole_fillets_of_a_few_bodies() {
    run("chfi3d_compute_small", 7);
}

#[test]
#[ignore = "needs OCCT_GOLDENS"]
fn whole_fillets_of_all_bodies() {
    run("chfi3d_compute", 1);
}

/// How long this thread has had a processor, in seconds.
fn processor_time() -> f64 {
    let stat = std::fs::read_to_string("/proc/thread-self/schedstat").unwrap_or_default();
    stat.split(' ').next().and_then(|t| t.parse::<f64>().ok()).unwrap_or(0.0) * 1.0e-9
}

/// The time of one fillet on each edge, for a comparison with the C++.
#[test]
#[ignore = "needs OCCT_GOLDENS; a measurement"]
fn time_of_fillets() {
    let (mut n, mut sum) = (0, 0.0);
    for c in occt_testkit::golden("chfi3d_compute") {
        if c["name"] == "many_at_edge" || c["name"] == "pipe_boss" {
            continue;
        }
        for i in 0..edges(&read(&c["brep"])).len() {
            let s = read(&c["brep"]);
            let e = edges(&s).swap_remove(i);
            let start = processor_time();
            let mut b = FilBuilder::new(&s, FilletShape::Rational, 1.0e-2);
            let _ = b.add(0.5, &e);
            if b.nb_elements() > 0 {
                n += 1;
                let _ = b.compute();
            }
            sum += processor_time() - start;
        }
    }
    println!("{n} fillets {sum:.3} s");
}
