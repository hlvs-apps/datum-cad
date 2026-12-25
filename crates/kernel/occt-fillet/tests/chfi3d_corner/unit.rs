// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
// Copyright (c) 1993-1999 Matra Datavision
// Copyright (c) 1999-2026 Open CASCADE SAS
//
// SPDX-License-Identifier: LGPL-2.1-only WITH OCCT-exception-1.0

//! `ChFi3d_Builder_C1.cxx`, `ChFi3d_Builder_C2.cxx`, `ChFi3d_FilBuilder_C2.cxx` and `ChFi3d_FilBuilder_C3.cxx` against
//! `oracle/chfi3d_corner.cpp`: fillets along one, two and three edges of every body, and what their corners leave in the
//! stripes and in the data structure.
//!
//! `ONLY=<body>` and `RUN=<number>` pick cases; `SHOW_ERRORS=1` tells each run and why a corner fails; `DUMP=<file>`
//! writes what the port makes of the last one. `STOP=<number>`: only so many corners, for the oracle too.

#[path = "../chfi3d_core/common.rs"]
#[allow(dead_code)]
mod common;
mod parts;

use occt_blend::chfids::{ChFiDSCommonPoint, ErrorStatus, HStripe};
use occt_geom::geom2d::{Curve2d, GeomCurve2d, HCurve2d};
use occt_geom::{Curve, Geom2dAdaptorCurve, GeomAdaptorCurve, GeomAdaptorSurface, GeomCurve, GeomSurface, HCurve};
use occt_geom::{HSurface, Surface};
use occt_topo::{topods, ShapeEnum, State};
use occt_topopebrep::ds::{HDataStructure, HInterference};
use serde_json::{json, Value};

use self::common::{difference, map, nearly, read, Index, Tally, L};
use super::{FilBuilder, FilletShape};
use crate::error::{Error, Result};

fn curve(l: &mut L, c: Option<&HCurve>) -> Result<()> {
    let Some(c) = c else {
        l.raw(Value::Null);
        return Ok(());
    };
    let mut o = L::new();
    let (a, b) = (c.first_parameter(), c.last_parameter());
    o.n(a).n(b).i(GeomAdaptorCurve::new(c)?.get_type() as i32);
    let (a, b) = (a.max(-20.0), b.min(20.0));
    for t in [0.0, 0.4, 1.0] {
        o.p(&c.value(a + (b - a) * t)?);
    }
    let mut basis = c;
    while let Curve::Trimmed(t) = &**basis {
        basis = t.basis_curve();
    }
    if let Curve::BSpline(s) = &**basis {
        o.i(s.degree()).i(s.nb_poles()).i(s.nb_knots());
    }
    l.raw(o.list());
    Ok(())
}

fn curve2d(l: &mut L, c: Option<&HCurve2d>) -> Result<()> {
    let Some(c) = c else {
        l.raw(Value::Null);
        return Ok(());
    };
    let mut o = L::new();
    let (a, b) = (c.first_parameter(), c.last_parameter());
    o.n(a).n(b).i(Geom2dAdaptorCurve::new(c)?.get_type() as i32);
    let (a, b) = (a.max(-20.0), b.min(20.0));
    for t in [0.0, 0.4, 1.0] {
        o.q(&c.value(a + (b - a) * t)?);
    }
    let mut basis = c;
    while let Curve2d::Trimmed(t) = &**basis {
        basis = t.basis_curve();
    }
    if let Curve2d::BSpline(s) = &**basis {
        o.i(s.degree()).i(s.nb_poles()).i(s.nb_knots());
    }
    l.raw(o.list());
    Ok(())
}

fn surface(l: &mut L, s: Option<&HSurface>) -> Result<()> {
    let Some(s) = s else {
        l.raw(Value::Null);
        return Ok(());
    };
    let mut o = L::new();
    let (a, b, c, d) = s.bounds();
    o.n(a).n(b).n(c).n(d).i(GeomAdaptorSurface::new(s)?.get_type() as i32);
    let (a, b, c, d) = (a.max(-20.0), b.min(20.0), c.max(-20.0), d.min(20.0));
    for (t, v) in [(0.0, 0.3), (0.4, 0.3), (1.0, 1.0)] {
        o.p(&s.d0(a + (b - a) * t, c + (d - c) * v)?);
    }
    let mut basis = s;
    while let Surface::RectangularTrimmed(t) = &**basis {
        basis = t.basis_surface();
    }
    if let Surface::BSpline(z) = &**basis {
        o.i(z.u_degree()).i(z.v_degree()).i(z.nb_u_poles()).i(z.nb_v_poles()).i(z.nb_u_knots()).i(z.nb_v_knots());
    }
    l.raw(o.list());
    Ok(())
}

fn point(l: &mut L, ix: &Index, p: &ChFiDSCommonPoint) -> Result<()> {
    let mut o = L::new();
    o.n(p.tolerance()).p(p.point()).b(p.is_on_arc()).b(p.is_vertex());
    if p.is_on_arc() {
        o.i(ix.of(p.arc()?)).n(p.parameter_on_arc()?).i(p.transition_on_arc()? as i32);
    }
    if p.is_vertex() {
        o.i(ix.of(p.vertex()?));
    }
    l.raw(o.list());
    Ok(())
}

fn interferences(l: &mut L, li: &[HInterference]) -> Result<()> {
    let mut all = L::new();
    for i in li {
        let i = i.get();
        let mut x = L::new();
        x.i(i.geometry_type() as i32).i(i.geometry()).i(i.support_type() as i32).i(i.support());
        x.i(i.transition().orientation(State::In) as i32);
        if let Some(c) = i.as_curve_point() {
            x.n(c.parameter());
        }
        if let Some(c) = i.as_surface_curve() {
            curve2d(&mut x, c.pcurve())?;
        }
        all.raw(x.list());
    }
    l.raw(all.list());
    Ok(())
}

fn stripe(l: &mut L, ix: &Index, st: &HStripe) -> Result<()> {
    let st = st.get();
    let mut r = L::new();
    r.i(st.solid_index());
    for f in [true, false] {
        let (u, v) = if st.curve(f) == 0 { (0.0, 0.0) } else { st.parameters(f) };
        r.i(st.curve(f)).n(u).n(v).i(st.index_point(f, 1)).i(st.index_point(f, 2)).i(st.is_in_ds(f));
        r.i(st.orientation_curve(f) as i32);
        curve2d(&mut r, if st.curve(f) == 0 { None } else { st.p_curve(f) })?;
    }
    for d in st.set_of_surf_data() {
        let d = d.get();
        let mut o = L::new();
        o.i(d.index_of_s1()).i(d.index_of_s2()).i(d.surf()).i(d.orientation() as i32);
        for s in [1, 2] {
            let f = d.interference(s);
            o.n(f.first_parameter()).n(f.last_parameter()).i(f.line_index()).i(f.transition() as i32);
            curve2d(&mut o, f.p_curve_on_face())?;
            curve2d(&mut o, f.p_curve_on_surf())?;
        }
        for f in [true, false] {
            for s in [1, 2] {
                point(&mut o, ix, d.vertex(f, s))?;
            }
        }
        r.raw(o.list());
    }
    l.raw(r.list());
    Ok(())
}

fn stripes(o: &mut L, ix: &Index, b: &FilBuilder) -> Result<()> {
    let mut all = L::new();
    for st in &b.my_list_stripe {
        stripe(&mut all, ix, st)?;
    }
    o.raw(all.list());
    Ok(())
}

fn state(o: &mut L, ix: &Index, b: &FilBuilder, shapes: &[occt_topo::Shape]) -> Result<()> {
    stripes(o, ix, b)?;
    let hds = b.hds();
    let ds = hds.ds();
    let (mut sh, mut su, mut cu, mut pt, mut rg, mut ev) =
        (L::new(), L::new(), L::new(), L::new(), L::new(), L::new());
    for i in 1..=ds.nb_shapes() {
        let mut x = L::new();
        let s = ds.shape(i, false);
        x.i(ix.of(&s));
        interferences(&mut x, &ds.shape_interferences(i, false)?)?;
        if ds.has_new_surface(&s) {
            surface(&mut x, ds.new_surface(&s).as_ref())?;
        }
        sh.raw(x.list());
    }
    for i in 1..=ds.nb_surfaces() {
        let mut x = L::new();
        x.n(ds.surface(i).tolerance());
        surface(&mut x, ds.surface(i).surface())?;
        interferences(&mut x, &ds.surface_interferences(i))?;
        su.raw(x.list());
    }
    for i in 1..=ds.nb_curves() {
        let mut x = L::new();
        x.n(ds.curve(i).tolerance());
        curve(&mut x, ds.curve(i).curve())?;
        interferences(&mut x, &ds.curve_interferences(i))?;
        cu.raw(x.list());
    }
    for i in 1..=ds.nb_points() {
        let p = ds.point(i)?;
        let mut x = L::new();
        x.n(p.tolerance()).p(p.point());
        pt.raw(x.list());
    }
    for g in &b.my_regul {
        rg.i(g.curve()).b(g.is_surface1()).i(g.s1()).b(g.is_surface2()).i(g.s2());
    }
    for (i, s) in shapes.iter().enumerate() {
        if let Some(li) = b.my_evi_map.seek(s) {
            let mut x = L::new();
            x.i(i as i32 + 1);
            li.iter().for_each(|&k| {
                x.i(k);
            });
            ev.raw(x.list());
        }
    }
    for part in [sh, su, cu, pt, rg, ev] {
        o.raw(part.list());
    }
    Ok(())
}

/// A failure as the C++ throws it: 2. Not a function without a port.
fn failed(what: &str, e: Error) -> Result<()> {
    if std::env::var_os("SHOW_ERRORS").is_some() {
        eprintln!("{what}: {e}");
    }
    match e {
        Error::NotImplemented(_) => Err(e),
        _ => Ok(()),
    }
}

/// Fillets along some edges, up to their corners; with `prepare` only what a corner of more than three edges has made at
/// the end of a fillet before.
fn corners(
    o: &mut L,
    ix: &Index,
    s: &occt_topo::Shape,
    shapes: &[occt_topo::Shape],
    run: &Value,
    prepare: bool,
) -> Result<()> {
    let es = map(s, ShapeEnum::Edge);
    let mut b = FilBuilder::new(s, FilletShape::Rational, 1.0e-2);
    for (e, r) in run[1].as_array().unwrap().iter().zip(run[2].as_array().unwrap()) {
        b.add(r.as_f64().unwrap(), &topods::edge(es.find_key(e.as_i64().unwrap() as usize))?)?;
    }
    o.i(b.nb_elements());
    if b.nb_elements() == 0 {
        return Ok(());
    }
    b.update_tolesp()?;
    b.reset()?;
    b.my_ds = HDataStructure::new();
    b.done = true;
    b.hasresult = false;
    b.fill_vertices()?;
    let mut bad = false;
    for st in &b.my_list_stripe.clone() {
        let sp = st.get().spine().unwrap().clone();
        sp.change(|s| s.set_error_status(ErrorStatus::Ok));
        if let Err(e) = b.perform_set_of_surf(&mut st.clone(), false) {
            failed("PerformSetOfSurf", e)?;
            bad = true;
        }
        bad |= !b.done;
        b.done = true;
    }
    o.b(bad);
    if bad {
        return Ok(());
    }
    stripes(o, ix, &b)?;
    let stop = std::env::var("STOP").map_or(b.my_v_data_map.extent(), |n| n.parse().unwrap());
    for j in 1..=stop {
        o.i(ix.of(b.my_v_data_map.find_key(j)?.as_shape()));
        match if prepare { b.perform_one_corner(j, true) } else { b.perform_fillet_on_vertex(j) } {
            Ok(()) => o.b(b.done),
            Err(e) => {
                failed(&format!("vertex {j}"), e)?;
                o.i(2);
                return Ok(());
            }
        };
        b.done = true;
    }
    state(o, ix, &b, shapes)
}

/// Runs in which `ProjLib_CompProjectedCurve` of OCCT fails on a curve along the border of a face that is cut out of a
/// periodic surface, and the port projects it: `has_seam` in DEPARTURES.md.
const PROJECTED: [(&str, &str, &[i64]); 7] = [
    ("chfi3d_corner_round", "round_100", &[121]),
    ("chfi3d_corner_round", "round_210", &[95]),
    ("chfi3d_corner_round_5", "round_100", &[132]),
    ("chfi3d_corner_random_5", "random_204", &[18, 59, 114, 115]),
    ("chfi3d_corner_random_5", "random_61", &[87, 88]),
    ("chfi3d_corner_random_5", "random_141", &[40]),
    (
        "chfi3d_corner_random_5",
        "random_116",
        &[
            24, 25, 26, 30, 31, 33, 34, 35, 39, 40, 41, 54, 57, 58, 59, 64, 65, 66, 70, 89, 90, 91, 92, 97, 98, 99, 100, 101,
            102, 103, 104, 113,
        ],
    ),
];

/// Three runs that end as OCCT's, with curves that lie within 1e-8 mm of OCCT's but have other parameters or degrees. The C++
/// raises the degree of a surface of the fillet in place when it lengthens a copy of it (GeomLib::ExtendSurfByLength), and works
/// on with the raised one. If it copies the surface first, all three are the same to the last bit.
const OTHER_CURVES: [(&str, &str, i64); 3] =
    [("chfi3d_corner_round_5", "round_59", 24), ("chfi3d_corner_random_5", "random_141", 1), ("chfi3d_corner_random_5", "random_51", 164)];

/// What the runs of one body or of all of them give.
#[derive(Default)]
struct Counts {
    t: Tally,
    before: Tally,
    not_ported: std::collections::BTreeMap<String, Vec<String>>,
    crashes: usize,
    raised: usize,
}

fn run_body(name: &str, c: &Value) -> Counts {
    let only = std::env::var("ONLY").unwrap_or_default();
    let number = std::env::var("RUN").ok().map(|n| n.parse::<i64>().unwrap());
    let Counts { mut t, mut before, mut not_ported, mut crashes, mut raised } = Counts::default();
    let body = c["name"].as_str().unwrap();
    if only.is_empty() || body == only {
        let prepare = c["prepare"] == true;
        for r in c["runs"].as_array().unwrap() {
            if number.is_some_and(|n| r[0] != n) {
                continue;
            }
            let what = format!("{body} {} {} {}", r[0], r[1], r[2]);
            if r[3] == "crash" {
                crashes += 1;
                common::must_end(&what, || {
                    let s = read(&c["brep"]);
                    let _ = corners(&mut L::new(), &Index::new(&s), &s, &[], r, prepare);
                });
                continue;
            }
            if std::env::var_os("SHOW_ERRORS").is_some() {
                eprintln!("{what}");
            }
            // Each run gets a body of its own: a fillet moves vertices and changes their tolerances.
            let s = read(&c["brep"]);
            let ix = Index::new(&s);
            let mut shapes = occt_topo::IndexedMapOfShape::new();
            occt_topo::top_exp::map_shapes_all(&s, &mut shapes, true, true);
            let mut o = L::new();
            let port = match corners(&mut o, &ix, &s, shapes.keys(), r, prepare) {
                Ok(()) => o.list(),
                Err(Error::NotImplemented(f)) => {
                    not_ported.entry(f.to_string()).or_default().push(what);
                    continue;
                }
                Err(e) => {
                    failed(&what, e).unwrap();
                    json!(["throw"])
                }
            };
            if let Some(file) = std::env::var_os("DUMP") {
                std::fs::write(file, port.to_string()).unwrap();
            }
            let head = |v: &Value| Value::Array(v.as_array().unwrap().iter().take(3).cloned().collect());
            if difference(&head(&port), &head(&r[3]), "").is_some() {
                before.check(|| what.clone(), &head(&port), &head(&r[3]));
            } else if PROJECTED.iter().any(|&(g, b, n)| g == name && b == body && n.iter().any(|n| r[0] == *n)) {
                println!("{what}: OCCT fails to project a curve");
            } else if OTHER_CURVES.iter().any(|&(g, b, n)| g == name && b == body && r[0] == n) {
                println!("{what}: other curves than OCCT's");
            } else if r[4] == 1 && difference(&port, &r[3], "").is_some() && nearly(&port, &r[3]) {
                // OCCT has raised the degree of the surface of a given face in place, which moves its points by
                // roundings and gives curves on it another degree: `extend_surface` in DEPARTURES.md.
                raised += 1;
            } else {
                t.check(|| what.clone(), &port, &r[3]);
            }
        }
    }
    Counts { t, before, not_ported, crashes, raised }
}

fn run(name: &str) {
    let Counts { mut t, mut before, mut not_ported, mut crashes, mut raised } = Counts::default();
    for c in common::side_by_side(&occt_testkit::golden(name), |c| run_body(name, c)) {
        t.add(c.t);
        before.add(c.before);
        for (f, whats) in c.not_ported {
            not_ported.entry(f).or_default().extend(whats);
        }
        crashes += c.crashes;
        raised += c.raised;
    }
    for (f, whats) in &not_ported {
        println!("not ported: {f} in {} runs, {}", whats.len(), whats[0]);
    }
    if crashes > 0 {
        println!("OCCT crashes in {crashes} runs");
    }
    if raised > 0 {
        println!("OCCT changes the given body in {raised} runs, which differ by roundings");
    }
    println!("different before the corners:");
    before.report();
    t.finish(name);
}

#[test]
fn the_corners_of_a_few_bodies() {
    run("chfi3d_corner_small");
}

/// Both ends of a closed contour lie at one vertex, and there a surface is taken away at each end.
#[test]
fn the_corner_where_a_contour_closes() {
    run("chfi3d_corner_closed");
}

#[test]
#[ignore = "needs OCCT_GOLDENS"]
fn the_corners_of_all_bodies() {
    run("chfi3d_corner_all");
}

#[test]
#[ignore = "needs OCCT_GOLDENS"]
fn the_corners_of_bodies_with_many_kinds() {
    run("chfi3d_corner_more");
}

#[test]
#[ignore = "needs OCCT_GOLDENS"]
fn the_corners_of_random_bodies() {
    run("chfi3d_corner_random");
    run("chfi3d_corner_random_5");
}

#[test]
#[ignore = "needs OCCT_GOLDENS"]
fn the_corners_of_round_bodies() {
    run("chfi3d_corner_round");
    run("chfi3d_corner_round_5");
}

#[test]
#[ignore = "needs OCCT_GOLDENS"]
fn a_face_extended_for_a_fillet() {
    run("chfi3d_corner_prepare");
}
