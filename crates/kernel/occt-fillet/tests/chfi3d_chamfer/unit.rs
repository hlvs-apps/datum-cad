// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
// Copyright (c) 1993-1999 Matra Datavision
// Copyright (c) 1999-2026 Open CASCADE SAS
//
// SPDX-License-Identifier: LGPL-2.1-only WITH OCCT-exception-1.0

//! `ChFi3d_ChBuilder` against `oracle/chfi3d_chamfer.cpp`: chamfers of every kind along the edges of every body and at its
//! vertices, the sections of a simulation, and the shapes that come out. Also fillets at vertices with many edges.
//!
//! `ONLY=<body>` and `RUN=<number>` pick cases; `DUMP=<folder>` writes both texts of the last shape that differs.

use occt_blend::chfids::{ChFiDSMap, ChamfMode};
use occt_check::Analyzer;
use occt_topo::{topods, Edge, Face, Shape, ShapeEnum};
use serde_json::{json, Value};

use super::walk_tests::common::{equal, map, read, Index, Tally, L};
use super::walk_tests::compute::{differs, made};
use super::{ChBuilder, FilBuilder, FilletShape};
use crate::error::{Error, Result};

/// The lines of the sections of a simulation.
fn sections(o: &mut L, b: &mut ChBuilder) -> Result<()> {
    for i in 1..=b.nb_elements() {
        let mut c = L::new();
        c.t(|c| {
            b.simulate(i)?;
            c.i(b.nb_surf(i)?);
            for k in 1..=b.nb_surf(i)? {
                let Some(s) = b.sect(i, k)? else {
                    c.raw(Value::Null);
                    continue;
                };
                c.i(s.len() as i32);
                for x in s.iter() {
                    let (l, f, t) = x.get_lin();
                    let l = l.unwrap_or_default();
                    c.p(l.location()).v(&occt_gp::Vec3::from_dir(l.direction())).n(f).n(t);
                }
            }
            Ok(())
        });
        o.raw(c.list());
    }
    Ok(())
}

/// A contour whose distances are set after it was made, and what it says of them.
fn set_later(b: &mut ChBuilder, c: i32, a: &[f64], f: &Face) -> Value {
    let mut s = L::new();
    s.t(|_| b.set_dist(a[0], c, f));
    s.t(|s| {
        let mut d = 0.0;
        b.get_dist(c, &mut d)?;
        s.n(d).i(b.is_chamfer(c)? as i32);
        Ok(())
    });
    let (mut d, mut e) = (0.0, 0.0);
    s.t(|s| {
        b.get_dist_angle(c, &mut d, &mut e)?;
        s.n(d);
        Ok(())
    });
    s.t(|_| b.set_dist_angle(a[0], a[1], c, f));
    s.t(|s| {
        b.get_dist_angle(c, &mut d, &mut e)?;
        s.n(d).n(e).i(b.is_chamfer(c)? as i32);
        Ok(())
    });
    b.reset_contour(c).unwrap();
    s.t(|_| b.set_dists(a[0], a[1], c, f));
    s.t(|s| {
        b.dists(c, &mut d, &mut e)?;
        s.n(d).n(e).i(b.is_chamfer(c)? as i32);
        Ok(())
    });
    s.list()
}

fn chamfer(brep: &Value, r: &Value, simul: bool) -> Result<(Value, Option<Shape>)> {
    // The tolerances of a body may grow: each run takes a new one.
    let s = &read(brep);
    let ix = &Index::new(s);
    let m = map(s, ShapeEnum::Edge);
    let es: Vec<Edge> =
        r["e"].as_array().unwrap().iter().map(|i| topods::edge(m.find_key(i.as_f64().unwrap() as usize)).unwrap()).collect();
    let refs: Vec<&Edge> = es.iter().collect();
    let a = occt_testkit::fs(&r["a"]);
    let kind = r["k"].as_i64().unwrap();
    let mut o = L::new();
    if kind == 7 {
        let mut b = FilBuilder::new(s, FilletShape::Rational, 1.0e-2);
        for e in &es {
            b.add(a[0], e)?;
        }
        o.i(b.nb_elements());
        if b.nb_elements() == 0 {
            return Ok((o.list(), None));
        }
        b.compute()?;
        return made(o, &mut b, s, ix, &refs);
    }
    let mut b = ChBuilder::new(s, 1.0e-2);
    b.set_mode(match kind {
        3 => ChamfMode::ConstThroatChamfer,
        4 => ChamfMode::ConstThroatWithPenetrationChamfer,
        _ => ChamfMode::ClassicChamfer,
    });
    let mut ef = ChFiDSMap::new();
    ef.fill(s, ShapeEnum::Edge, ShapeEnum::Face);
    for (j, e) in es.iter().enumerate() {
        let faces = ef.find_from_key(e)?;
        let mut f = &faces[0];
        if r["f"] == 1 {
            f = faces.iter().find(|g| !g.is_same(f)).unwrap_or(f);
        }
        let f = &topods::face(f)?;
        match (kind, j) {
            (0 | 3, _) | (6, 0) => b.add(a[0], e)?,
            (1 | 4 | 6, _) => b.add_dists(a[0], a[1], e, f)?,
            (2, _) => b.add_da(a[0], a[1], e, f)?,
            _ => {
                b.add_edge(e)?;
                let c = b.contains(e);
                if c != 0 {
                    o.raw(set_later(&mut b, c, &a, f));
                }
            }
        }
    }
    o.i(b.nb_elements());
    if b.nb_elements() == 0 {
        return Ok((o.list(), None));
    }
    if simul {
        sections(&mut o, &mut b)?;
        return Ok((o.list(), None));
    }
    b.compute()?;
    made(o, &mut b, s, ix, &refs)
}

/// Bodies with a face of revolution that is cut to a part of its circle. Of a curve along the border of such a face OCCT
/// projects only a part (DEPARTURES.md, `has_seam`): it loses the corner there, or a curve gets a large tolerance.
const CUT_FACES: [&str; 3] = ["l_fillet", "narrow_box", "strips"];

/// The run on one of them where the plate at the corner misses its border by 6 mm: OCCT does not come that far, and the port
/// makes a shape that is not valid.
const BAD_PLATE: (&str, usize) = ("strips", 84);

/// Are there three edges at a vertex, two of which have no face in common? Where three chamfers meet there, OCCT reads
/// distances and indices that it never wrote (`dis` in `ExtentThreeCorner`, `i` in `PerformThreeCorner`), and its answer
/// changes from call to call. In the port they are 0.
fn unset_in_occt(s: &Shape, r: &Value) -> bool {
    let (mut ve, mut ef) = (ChFiDSMap::new(), ChFiDSMap::new());
    ve.fill(s, ShapeEnum::Vertex, ShapeEnum::Edge);
    ef.fill(s, ShapeEnum::Edge, ShapeEnum::Face);
    let m = map(s, ShapeEnum::Edge);
    let chosen: Vec<Shape> =
        r["e"].as_array().unwrap().iter().map(|i| m.find_key(i.as_f64().unwrap() as usize).clone()).collect();
    let apart = |a: &Shape, b: &Shape| {
        let (f, g) = (ef.find_from_key(a).unwrap(), ef.find_from_key(b).unwrap());
        !f.iter().any(|x| g.iter().any(|y| x.is_same(y)))
    };
    map(s, ShapeEnum::Vertex).iter().any(|v| {
        let at = ve.find_from_key(v).unwrap();
        let at: Vec<&Shape> = chosen.iter().filter(|e| at.iter().any(|x| x.is_same(e))).collect();
        at.len() > 2 && at.iter().any(|a| at.iter().any(|b| apart(a, b)))
    })
}

/// Does BRepCheck find a fault? Without the test of a pcurve that crosses itself where that is not ported.
fn valid(s: &Shape) -> bool {
    match Analyzer::new(s, true) {
        Err(occt_check::Error::NotImplemented(_)) => Analyzer::new(s, false),
        a => a,
    }
    .is_ok_and(|a| a.is_valid(s).unwrap_or(false))
}

fn run(name: &str) {
    let only = std::env::var("ONLY").unwrap_or_default();
    let number = std::env::var("RUN").ok().map(|n| n.parse::<usize>().unwrap());
    let mut t = Tally::default();
    let mut notes = Vec::new();
    let (mut same_shapes, mut shapes, mut thrown) = (0, 0, 0);
    let mut lost = std::collections::BTreeMap::<String, usize>::new();
    for c in occt_testkit::golden(name) {
        let body = c["name"].as_str().unwrap();
        if !only.is_empty() && body != only {
            continue;
        }
        for (n, r) in c["runs"].as_array().unwrap().iter().enumerate() {
            if number.is_some_and(|k| k != n) {
                continue;
            }
            for (key, simul) in [("s", true), ("r", false)] {
                let Some(y) = r.get(key) else { continue };
                let kind = r["k"].as_i64().unwrap();
                let what = format!("{body} {n} {key} k{} {} {} f{}", r["k"], r["e"], r["a"], r["f"]);
                if y == &json!(["crash"]) || y == &json!(["hangs"]) {
                    *lost.entry(format!("OCCT {}", y[0])).or_default() += 1;
                    continue;
                }
                let mut y = y.as_array().unwrap().clone();
                let brep = y.pop_if(|b| b.as_str().is_some_and(|b| b.starts_with('#') || b.len() > 100));
                if y == [json!("throw")] {
                    thrown += 1;
                }
                match chamfer(&c["brep"], r, simul) {
                    Err(Error::NotImplemented(f)) => *lost.entry(format!("not ported: {f}")).or_default() += 1,
                    Err(e) => t.check(|| format!("{what} ({e})"), &json!(["throw"]), &Value::Array(y)),
                    Ok((o, shape)) => {
                        if CUT_FACES.contains(&body) && !equal(&o, &Value::Array(y.clone())) {
                            if shape.as_ref().is_some_and(valid) {
                                *lost.entry("a valid shape that OCCT does not make so".into()).or_default() += 1;
                                continue;
                            } else if (body, n) == BAD_PLATE {
                                *lost.entry("no valid shape, and OCCT makes none".into()).or_default() += 1;
                                continue;
                            }
                        }
                        if kind != 7 && !equal(&o, &Value::Array(y.clone())) && unset_in_occt(&read(&c["brep"]), r) {
                            *lost.entry("OCCT reads what it never wrote".into()).or_default() += 1;
                            continue;
                        }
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
    }
    for n in &notes {
        println!("{n}");
    }
    for (what, n) in &lost {
        println!("{what}: {n} runs");
    }
    println!("{name}: {same_shapes} of {shapes} shapes are the same; OCCT throws in {thrown} runs");
    t.finish(name);
    assert_eq!(same_shapes, shapes);
}

#[test]
fn chamfers_of_a_few_bodies() {
    run("chfi3d_chamfer_small");
}

#[test]
#[ignore = "needs OCCT_GOLDENS"]
fn chamfers_of_all_bodies() {
    run("chfi3d_chamfer");
}

#[test]
#[ignore = "needs OCCT_GOLDENS"]
fn chamfers_of_bodies_with_many_corners() {
    run("chfi3d_chamfer_more");
}

#[test]
#[ignore = "needs OCCT_GOLDENS"]
fn chamfers_of_random_bodies() {
    run("chfi3d_chamfer_random");
}
