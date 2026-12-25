// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
// Copyright (c) 1993-1999 Matra Datavision
// Copyright (c) 1999-2026 Open CASCADE SAS
//
// SPDX-License-Identifier: LGPL-2.1-only WITH OCCT-exception-1.0

//! `ChFi3d_Builder_6.cxx`, `ChFi3d_Builder_SpKP.cxx` and `ChFi3d_FilBuilder.cxx` against `oracle/chfi3d_surf.cpp`:
//! fillets along the edges of every body, as surfaces and as a simulation, and the functions below them.

#[path = "../chfi3d_core/common.rs"]
#[allow(dead_code, clippy::duplicate_mod)]
mod common;
#[path = "parts.rs"]
mod parts;

use occt_blend::chfids::{AnySpine, ChFiDSCommonPoint, ChFiDSFaceInterference, HSurfData};
use occt_geom::geom2d::{Curve2d, GeomCurve2d, HCurve2d};
use occt_geom::{Curve, GeomCurve, GeomSurface, HCurve, HSurface, Surface};
use occt_gp::{Vec3, XY};
use occt_topo::{topods, Edge, ShapeEnum};
use occt_topopebrep::ds::DataStructure;
use serde_json::{json, Value};

use super::{FilBuilder, FilletShape};
use crate::error::Result;
use common::{map, read, Index, Tally, L};

/// Of a long list only some are written: the step over it.
fn stride(n: usize) -> usize {
    1 + n / 60
}

fn some_of(o: &mut L, degree: i32, rational: bool, knots: &[f64], mults: &[i32]) {
    o.i(degree).i(knots.len() as i32).b(rational);
    for (k, m) in knots.iter().zip(mults).step_by(stride(knots.len())) {
        o.n(*k).i(*m);
    }
}

/// A curve: its range, three points with their derivatives, and the poles and knots of a spline.
fn some_curve(l: &mut L, c: Option<&HCurve>) {
    let Some(c) = c else {
        l.raw(Value::Null);
        return;
    };
    let mut o = L::new();
    let (a, b) = (c.first_parameter().max(-20.0), c.last_parameter().min(20.0));
    o.n(c.first_parameter()).n(c.last_parameter()).b(c.is_periodic());
    for t in [0.0, 0.4, 1.0] {
        let d = c.d1(a + (b - a) * t).unwrap();
        o.p(&d.p).v(&d.d1);
    }
    if let Curve::BSpline(s) = &**c {
        some_of(&mut o, s.degree(), s.is_rational(), s.knots(), s.multiplicities());
        for (p, w) in s.poles().iter().zip(s.weights()).step_by(stride(s.poles().len())) {
            o.p(p).n(w);
        }
    }
    l.raw(o.list());
}

fn some_curve2d(l: &mut L, c: Option<&HCurve2d>) {
    let Some(c) = c else {
        l.raw(Value::Null);
        return;
    };
    let mut o = L::new();
    let (a, b) = (c.first_parameter().max(-20.0), c.last_parameter().min(20.0));
    o.n(c.first_parameter()).n(c.last_parameter()).b(c.is_periodic());
    for t in [0.0, 0.4, 1.0] {
        let d = c.d1(a + (b - a) * t).unwrap();
        o.q(&d.p).w(&d.d1);
    }
    if let Curve2d::BSpline(s) = &**c {
        some_of(&mut o, s.degree(), s.is_rational(), s.knots(), s.multiplicities());
        for (p, w) in s.poles().iter().zip(s.weights()).step_by(stride(s.poles().len())) {
            o.q(p).n(w);
        }
    }
    l.raw(o.list());
}

fn surface(l: &mut L, s: Option<&HSurface>) -> Result<()> {
    let Some(s) = s else {
        l.raw(Value::Null);
        return Ok(());
    };
    let mut o = L::new();
    let (a, b, c, d) = s.bounds();
    o.n(a).n(b).n(c).n(d);
    let (a, b, c, d) = (a.max(-9.0), b.min(9.0), c.max(-9.0), d.min(9.0));
    for t in [0.2, 0.7] {
        let r = s.d1(a + (b - a) * t, c + (d - c) * t * t)?;
        o.p(&r.p).v(&r.d1u).v(&r.d1v);
    }
    if let Surface::BSpline(g) = &**s {
        o.i(g.u_degree()).i(g.v_degree()).i(g.nb_u_poles()).i(g.nb_v_poles()).b(g.is_u_rational()).b(g.is_v_rational());
        for (k, m) in g.u_knots().iter().zip(g.u_multiplicities()).step_by(stride(g.u_knots().len())) {
            o.n(*k).i(*m);
        }
        for (k, m) in g.v_knots().iter().zip(g.v_multiplicities()).step_by(stride(g.v_knots().len())) {
            o.n(*k).i(*m);
        }
        for i in 1..=g.nb_u_poles() {
            for j in (1..=g.nb_v_poles()).step_by(stride(g.nb_v_poles() as usize)) {
                o.p(&g.pole(i, j)?).n(g.weight(i, j)?);
            }
        }
    }
    l.raw(o.list());
    Ok(())
}

fn point(l: &mut L, ix: &Index, p: &ChFiDSCommonPoint) -> Result<()> {
    let mut o = L::new();
    o.n(p.tolerance()).p(p.point()).n(p.parameter()).b(p.is_on_arc()).b(p.is_vertex()).b(p.has_vector());
    if p.is_on_arc() {
        o.i(ix.of(p.arc()?)).n(p.parameter_on_arc()?).i(p.transition_on_arc()? as i32);
    }
    if p.is_vertex() {
        o.i(ix.of(p.vertex()?));
    }
    if p.has_vector() {
        o.v(p.vector()?);
    }
    l.raw(o.list());
    Ok(())
}

fn interference(l: &mut L, ds: &DataStructure, f: &ChFiDSFaceInterference) {
    let mut o = L::new();
    o.i(f.line_index()).i(f.transition() as i32).n(f.first_parameter()).n(f.last_parameter());
    if f.line_index() != 0 {
        let c = ds.curve(f.line_index());
        o.n(c.tolerance());
        some_curve(&mut o, c.curve());
    }
    some_curve2d(&mut o, f.p_curve_on_face());
    some_curve2d(&mut o, f.p_curve_on_surf());
    l.raw(o.list());
}

fn data(l: &mut L, ix: &Index, ds: &DataStructure, d: &HSurfData) -> Result<()> {
    let d = d.get();
    let mut o = L::new();
    let shape = |i: i32| if i == 0 { -7 } else { ix.of(&ds.shape(i, true)) };
    o.i(shape(d.index_of_s1())).i(shape(d.index_of_s2())).i(d.orientation() as i32).b(d.twist_on_s1()).b(d.twist_on_s2());
    o.n(d.first_spine_param()).n(d.last_spine_param()).n(d.first_extension_value()).n(d.last_extension_value());
    let (a, b, c, e) = d.get_2d_points();
    o.q(&a).q(&b).q(&c).q(&e);
    for first in [true, false] {
        for s in [1, 2] {
            point(&mut o, ix, d.vertex(first, s))?;
        }
    }
    o.i(d.surf());
    if d.surf() != 0 {
        let s = ds.surface(d.surf());
        o.n(s.tolerance());
        surface(&mut o, s.surface())?;
        interference(&mut o, ds, d.interference_on_s1());
        interference(&mut o, ds, d.interference_on_s2());
    }
    match d.simul() {
        None => {
            o.raw(Value::Null);
        }
        Some(sec) => {
            let mut q = L::new();
            q.i(sec.len() as i32);
            for s in sec.iter().step_by(stride(sec.len())) {
                let (c, f, la) = s.get_circ();
                let c = c.unwrap();
                q.n(f).n(la).p(c.location()).v(&Vec3::from_dir(c.axis().direction()));
                q.v(&Vec3::from_dir(c.x_axis().direction())).n(c.radius());
            }
            o.raw(q.list());
        }
    }
    l.raw(o.list());
    Ok(())
}

fn spine(l: &mut L, sp: &AnySpine) -> Result<()> {
    let mut o = L::new();
    o.n(sp.first_parameter()).n(sp.last_parameter()?).i(sp.error_status() as i32).b(sp.has_first_tgt()).b(sp.has_last_tgt());
    l.raw(o.list());
    Ok(())
}

/// The radii of a fillet along the contour of an edge.
fn radii(b: &mut FilBuilder, e: &Edge, kind: i64, r: f64) -> Result<()> {
    if kind == 0 {
        return b.add(r, e);
    }
    b.add_edge(e)?;
    let ic = b.contains(e);
    if ic == 0 {
        return Ok(());
    }
    let (v1, v2) = (b.first_vertex(ic)?, b.last_vertex(ic)?);
    b.set_radius_on_vertex(r, ic, &v1)?;
    b.set_radius_on_vertex(1.7 * r, ic, &v2)?;
    if kind == 2 {
        b.set_radius(&XY::new(0.4, 0.6 * r), ic, 1)?;
    }
    Ok(())
}

const SHAPES: [FilletShape; 3] = [FilletShape::Rational, FilletShape::QuasiAngular, FilletShape::Polynomial];

/// One fillet: its surfaces or its sections. `longer` moves the ends of the spine first, as `Compute` does.
fn one(s: &occt_topo::Shape, ix: &Index, e: &Edge, c: &Value) -> Result<L> {
    let mut o = L::new();
    let mut f = FilBuilder::new(s, SHAPES[c[3].as_u64().unwrap() as usize], 1.0e-2);
    radii(&mut f, e, c[1].as_i64().unwrap(), c[2].as_f64().unwrap())?;
    let Some(mut st) = f.my_list_stripe.first().cloned() else { return Ok(o) };
    let sp = st.get().spine().cloned().unwrap();
    if c[5] == 1 {
        let (v1, v2) = (sp.get().first_vertex()?, sp.get().last_vertex()?);
        f.fil_extent_one_corner(&v1, &st)?;
        if !sp.get().is_closed()? {
            f.fil_extent_one_corner(&v2, &st)?;
        }
    }
    let simul = c[4] == 1;
    o.t(|q| {
        if simul {
            f.simulate(1)?;
        } else {
            f.perform_set_of_surf(&mut st, false)?;
        }
        q.b(f.is_done()).i(f.nb_surf(1)?);
        Ok(())
    });
    spine(&mut o, &sp.get())?;
    let hds = f.hds();
    for d in st.get().set_of_surf_data() {
        data(&mut o, ix, hds.ds(), d)?;
    }
    Ok(o)
}

fn fillets(t: &mut Tally, c: &Value) {
    let name = c["name"].as_str().unwrap();
    if std::env::var("BODY").is_ok_and(|b| b != name) {
        return;
    }
    let s = read(&c["brep"]);
    let ix = Index::new(&s);
    let es = map(&s, ShapeEnum::Edge);
    for c in c["fillets"].as_array().unwrap() {
        if c[6] == "crash" {
            continue;
        }
        let e = topods::edge(es.find_key(c[0].as_u64().unwrap() as usize)).unwrap();
        let what = format!("{name} edge {} kind {} r {} shape {} simul {} longer {}", c[0], c[1], c[2], c[3], c[4], c[5]);
        if std::env::var("CASE").is_ok_and(|b| !what.contains(&b)) {
            continue;
        }
        if std::env::var("LOUD").is_ok() {
            println!("{what}");
        }
        let port = match one(&s, &ix, &e, c) {
            Ok(l) => l.list(),
            Err(e) => {
                if std::env::var("CASE").is_ok() {
                    println!("{what}: {e}");
                }
                json!(["throw"])
            }
        };
        if let Ok(to) = std::env::var("DUMP") {
            std::fs::write(to, port.to_string()).unwrap();
        }
        // Where OCCT makes a surface without numbers, only what it says about it counts.
        if c[6].to_string().contains("\"nan\"") {
            t.check(|| what.clone(), &json!([port[0], port[1]]), &json!([c[6][0], c[6][1]]));
            continue;
        }
        t.check(|| what.clone(), &port, &c[6]);
    }
}

fn run(golden: &str) {
    let mut t = Tally::default();
    for c in occt_testkit::golden(golden) {
        fillets(&mut t, &c);
    }
    t.finish(golden);
}

fn run_parts(golden: &str) {
    let mut t = Tally::default();
    for c in occt_testkit::golden(golden) {
        let name = c["name"].as_str().unwrap();
        if std::env::var("BODY").is_ok_and(|b| b != name) {
            continue;
        }
        parts::check(&mut t, name, &read(&c["brep"]), &c["parts"]);
    }
    t.finish(golden);
}

#[test]
fn few_fillets() {
    run("chfi3d_surf_small");
}

#[test]
fn few_parts() {
    run_parts("chfi3d_surf_small");
}

#[test]
#[ignore = "needs OCCT_GOLDENS"]
fn all_parts() {
    run_parts("chfi3d_surf");
}

#[test]
#[ignore = "needs OCCT_GOLDENS"]
fn more_parts() {
    run_parts("chfi3d_surf_more");
}

#[test]
#[ignore = "needs OCCT_GOLDENS"]
fn all_fillets() {
    run("chfi3d_surf");
}

#[test]
#[ignore = "needs OCCT_GOLDENS"]
fn more_fillets() {
    run("chfi3d_surf_more");
}
