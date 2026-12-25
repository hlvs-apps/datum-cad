// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
// Copyright (c) 1993-1999 Matra Datavision
// Copyright (c) 1999-2026 Open CASCADE SAS
//
// SPDX-License-Identifier: LGPL-2.1-only WITH OCCT-exception-1.0

//! `ChFi3d_ChBuilder` against `oracle/chfi3d_chamfer.cpp`: chamfers of every kind along the edges of every body and at its
//! vertices, the sections of a simulation, and the shapes that come out. Also fillets at vertices with many edges.
//!
//! `ONLY=<body>` and `RUN=<number>` pick cases; `DUMP=<folder>` writes both texts of the last shape that differs,
//! `SHAPES=<folder>` every shape; `SHOW_ERRORS=1` names the runs that differ.

use occt_blend::chfids::{ChFiDSMap, ChamfMode};
use occt_brepadaptor::BRepAdaptorSurface;
use occt_check::Analyzer;
use occt_geom::SurfaceType;
use occt_topo::{topods, Edge, Face, Shape, ShapeEnum};
use serde_json::{json, Value};

use super::walk_tests::common::{equal, map, must_end, nearly, read, side_by_side, Index, Tally, L};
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

/// Which chamfer to make, and how.
#[derive(Clone, Copy, PartialEq)]
enum Way {
    /// The sections alone.
    Simulate,
    AsOcct,
    /// Without the faults of OCCT that DEPARTURES.md names.
    Repaired,
}

fn chamfer(brep: &Value, r: &Value, way: Way) -> Result<(Value, Option<Shape>)> {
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
        if way == Way::Repaired {
            b.repair();
        }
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
    if way == Way::Repaired {
        b.repair();
    }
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
    if way == Way::Simulate {
        sections(&mut o, &mut b)?;
        return Ok((o.list(), None));
    }
    b.compute()?;
    made(o, &mut b, s, ix, &refs)
}

/// Why a run may differ from OCCT's, each with a test of what must hold all the same.
///
/// Of a curve along the border of a face of revolution that is cut to a part of its circle OCCT projects only a part
/// (DEPARTURES.md, `has_seam`): it loses the corner there, or a curve gets a large tolerance. The port's shape is valid.
const CUT_FACE: &str = "a valid shape that OCCT does not make so";
/// The same, but the port makes no valid shape either: mostly the plate at the corner misses its border. OCCT with the
/// projection repaired in the same way makes the very same shapes.
const NOT_VALID: &str = "no valid shape, and another failure in OCCT";
/// OCCT raises the degree of the spline surface of a given face in place (DEPARTURES.md, `extend_surface`). The numbers are
/// the same but for roundings.
const RAISED: &str = "OCCT has changed the given face";
/// All numbers of the run are the same, and of OCCT's text there is only a hash. Wherever such texts were compared whole, OCCT
/// had raised the degree of a spline surface of the given body.
const TEXT: &str = "another text with the same numbers";
/// See [`unset_in_occt`].
const UNSET: &str = "OCCT reads what it never wrote";

/// Has the body a face of revolution that is cut to a part of its circle, and has it a face on a spline surface?
fn kinds_of_faces(s: &Shape) -> (bool, bool) {
    let faces = map(s, ShapeEnum::Face);
    let on = |f: &Shape| BRepAdaptorSurface::new(&topods::face(f).unwrap(), true).unwrap();
    let cut = |a: &BRepAdaptorSurface| {
        a.is_u_periodic() && a.last_u_parameter() - a.first_u_parameter() < a.u_period().unwrap() - 1.0e-9
    };
    let spline = |a: &BRepAdaptorSurface| matches!(a.get_type(), SurfaceType::BSplineSurface | SurfaceType::BezierSurface);
    (faces.iter().any(|f| cut(&on(f))), faces.iter().any(|f| spline(&on(f))))
}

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

fn valid(s: &Shape) -> bool {
    Analyzer::new(s, true).is_ok_and(|a| a.is_valid(s).unwrap_or(false))
}

/// What the runs of one body or of all of them give.
#[derive(Default)]
struct Counts {
    t: Tally,
    notes: Vec<String>,
    same_shapes: usize,
    shapes: usize,
    thrown: usize,
    /// The runs that differ, by the reason.
    lost: std::collections::BTreeMap<String, Vec<String>>,
}

fn run_body(c: &Value) -> Counts {
    let only = std::env::var("ONLY").unwrap_or_default();
    let number = std::env::var("RUN").ok().map(|n| n.parse::<usize>().unwrap());
    let Counts { mut t, mut notes, mut same_shapes, mut shapes, mut thrown, mut lost } = Counts::default();
    let body = c["name"].as_str().unwrap();
    if only.is_empty() || body == only {
        let given = read(&c["brep"]);
        let (cut_face, spline_face) = kinds_of_faces(&given);
        for (n, r) in c["runs"].as_array().unwrap().iter().enumerate() {
            if number.is_some_and(|k| k != n) {
                continue;
            }
            for (key, simul) in [("s", true), ("r", false)] {
                let Some(y) = r.get(key) else { continue };
                let what = format!("{body} {n} {key} k{} {} {} f{}", r["k"], r["e"], r["a"], r["f"]);
                let mut count = |why: &str| lost.entry(why.to_string()).or_default().push(what.clone());
                if y == &json!(["crash"]) || y == &json!(["hangs"]) {
                    count(&format!("OCCT {}", y[0]));
                    let way = if simul { Way::Simulate } else { Way::AsOcct };
                    must_end(&what, || drop(chamfer(&c["brep"], r, way)));
                    continue;
                }
                let mut y = y.as_array().unwrap().clone();
                let brep = y.pop_if(|b| b.as_str().is_some_and(|b| b.starts_with('#') || b.len() > 100));
                if y == [json!("throw")] {
                    thrown += 1;
                }
                let y = Value::Array(y);
                let (o, shape) = match chamfer(&c["brep"], r, if simul { Way::Simulate } else { Way::AsOcct }) {
                    Err(Error::NotImplemented(f)) => {
                        count(&format!("not ported: {f}"));
                        continue;
                    }
                    Err(e) => {
                        let thrown = json!(["throw"]);
                        if cut_face && y != thrown {
                            count(NOT_VALID);
                        } else {
                            t.check(|| format!("{what} ({e})"), &thrown, &y);
                        }
                        continue;
                    }
                    Ok(made) => made,
                };
                if let (Some(folder), Some(shape)) = (std::env::var_os("SHAPES"), &shape) {
                    let file = std::path::Path::new(&folder).join(format!("{body}-{n}.brep"));
                    std::fs::write(file, occt_topo::brep_tools::write(shape)).unwrap();
                }
                let same = equal(&o, &y);
                let other_text = match (&shape, &brep) {
                    (Some(shape), Some(brep)) => differs(shape, brep.as_str().unwrap()),
                    _ => None,
                };
                let why = if same && other_text.is_none() {
                    None
                } else if same {
                    brep.as_ref().is_some_and(|b| b.as_str().is_some_and(|b| b.starts_with('#'))).then_some(TEXT)
                } else if spline_face && nearly(&o, &y) {
                    Some(RAISED)
                } else if cut_face && shape.as_ref().is_some_and(valid) {
                    Some(CUT_FACE)
                } else if r["k"] != 7 && unset_in_occt(&given, r) {
                    Some(UNSET)
                } else if cut_face {
                    Some(NOT_VALID)
                } else {
                    None
                };
                if let Some(why) = why {
                    count(why);
                    continue;
                }
                t.check(|| what.clone(), &o, &y);
                shapes += usize::from(brep.is_some());
                match other_text {
                    None => same_shapes += usize::from(brep.is_some()),
                    Some(d) => notes.push(format!("{what}: the shape differs: {d}")),
                }
            }
        }
    }
    Counts { t, notes, same_shapes, shapes, thrown, lost }
}

/// Compares all runs of `name`. `most`: how many of them may differ for each of the reasons above.
fn run(name: &str, most: &[(&str, usize)]) {
    let Counts { mut t, mut notes, mut same_shapes, mut shapes, mut thrown, mut lost } = Counts::default();
    for c in side_by_side(&occt_testkit::golden(name), run_body) {
        t.add(c.t);
        notes.extend(c.notes);
        same_shapes += c.same_shapes;
        shapes += c.shapes;
        thrown += c.thrown;
        for (why, runs) in c.lost {
            lost.entry(why).or_default().extend(runs);
        }
    }
    for n in &notes {
        println!("{n}");
    }
    for (why, runs) in &lost {
        println!("{why}: {} runs", runs.len());
        if std::env::var_os("SHOW_ERRORS").is_some() {
            println!("  {}", runs.join("\n  "));
        }
    }
    println!("{name}: {same_shapes} of {shapes} shapes are the same; OCCT throws in {thrown} runs");
    t.finish(name);
    assert_eq!(same_shapes, shapes);
    if std::env::var_os("ONLY").is_none() {
        for why in [CUT_FACE, NOT_VALID, RAISED, UNSET, TEXT] {
            let n = most.iter().find(|e| e.0 == why).map_or(0, |e| e.1);
            let found = lost.get(why).map_or(0, Vec::len);
            assert!(found <= n, "{why}: {found} runs, at most {n} are known");
        }
    }
}

#[test]
fn chamfers_of_a_few_bodies() {
    run("chfi3d_chamfer_small", &[]);
}

#[test]
#[ignore = "needs OCCT_GOLDENS"]
fn chamfers_of_all_bodies() {
    run("chfi3d_chamfer", &[(CUT_FACE, 245), (NOT_VALID, 1)]);
}

#[test]
#[ignore = "needs OCCT_GOLDENS"]
fn chamfers_of_bodies_with_many_corners() {
    run("chfi3d_chamfer_more", &[(TEXT, 16), (UNSET, 36)]);
}

#[test]
#[ignore = "needs OCCT_GOLDENS"]
fn chamfers_of_random_bodies() {
    run("chfi3d_chamfer_random", &[(TEXT, 255), (RAISED, 26), (CUT_FACE, 27), (NOT_VALID, 14), (UNSET, 21)]);
}

/// Bodies without one face: corners at a free border.
#[test]
#[ignore = "needs OCCT_GOLDENS"]
fn chamfers_of_open_bodies() {
    run("chfi3d_chamfer_open", &[(TEXT, 16)]);
}

/// Chamfers without the faults of OCCT: where OCCT makes a sound body, there is one too, and it differs only a little.
fn repaired(name: &str) {
    let only = std::env::var("ONLY").unwrap_or_default();
    let told = side_by_side(&occt_testkit::golden(name), |c| {
        let body = c["name"].as_str().unwrap();
        let (mut n, mut told) = (0, Vec::new());
        for (i, r) in c["runs"].as_array().unwrap().iter().enumerate() {
            if !only.is_empty() && body != only {
                break;
            }
            let made = std::panic::catch_unwind(|| chamfer(&c["brep"], r, Way::AsOcct));
            if made.is_err() {
                told.push(format!("{body} {i} k{} {} {}: PANIC", r["k"], r["e"], r["a"]));
            }
            let Ok(Ok((o, Some(theirs)))) = made else { continue };
            if !valid(&theirs) {
                continue;
            }
            n += 1;
            let what = format!("{body} {i} k{} {} {}", r["k"], r["e"], r["a"]);
            match chamfer(&c["brep"], r, Way::Repaired) {
                Err(e) => told.push(format!("{what}: LOST {e}")),
                Ok((_, None)) => told.push(format!("{what}: LOST not done")),
                Ok((_, Some(s))) if !valid(&s) => told.push(format!("{what}: LOST not sound")),
                Ok((p, Some(s))) => {
                    if let Some(d) = occt_testkit_difference(&p, &o) {
                        let (v, w) = (volume(&s), volume(&theirs));
                        told.push(format!("{what}: {:e} of {w}, {d}", v - w));
                    }
                }
            }
        }
        (n, told)
    });
    println!("{name}: {} sound bodies", told.iter().map(|t| t.0).sum::<usize>());
    for t in told.iter().flat_map(|t| &t.1) {
        println!("{t}");
    }
}

fn occt_testkit_difference(a: &Value, b: &Value) -> Option<String> {
    super::walk_tests::common::difference(a, b, "")
}

fn volume(s: &Shape) -> f64 {
    occt_gprop::brep_gprop::volume_properties(s, false, false).unwrap().mass()
}

#[test]
#[ignore = "needs OCCT_GOLDENS"]
fn repaired_chamfers() {
    for name in ["chfi3d_chamfer", "chfi3d_chamfer_more", "chfi3d_chamfer_random"] {
        repaired(name);
    }
}
