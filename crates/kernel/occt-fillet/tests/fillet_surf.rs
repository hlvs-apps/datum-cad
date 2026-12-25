// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
// Copyright (c) 1993-1999 Matra Datavision
// Copyright (c) 1999-2026 Open CASCADE SAS
//
// SPDX-License-Identifier: LGPL-2.1-only WITH OCCT-exception-1.0

//! `FilletSurf_Builder` against `oracle/fillet_surf.cpp`: the surfaces of fillets along chains of edges, their curves on the
//! faces, where they start and end, the sections of a simulation, and the errors of lists of edges that give none.

#[path = "chfi3d_core/common.rs"]
#[allow(dead_code)]
mod common;

use common::{map, read, Index, Tally, L};
use occt_fillet::fillet_surf::FilletSurfBuilder;
use occt_fillet::{Error, Result};
use occt_geom::{Curve, GeomCurve, GeomSurface, HSurface, Surface};
use occt_gp::{Pnt, Vec3};
use occt_topo::{Shape, ShapeEnum};
use serde_json::{json, Value};

fn surface(l: &mut L, s: Option<&HSurface>) -> Result<()> {
    let Some(s) = s else {
        l.raw(Value::Null);
        return Ok(());
    };
    let mut o = L::new();
    let (a, b, c, d) = s.bounds();
    o.n(a).n(b).n(c).n(d);
    for i in 0..=3 {
        for j in 0..=3 {
            let x = s.d1(a + (b - a) * f64::from(i) / 3.0, c + (d - c) * f64::from(j) / 3.0)?;
            o.p(&x.p).v(&x.d1u).v(&x.d1v);
        }
    }
    if let Surface::BSpline(t) = &**s {
        o.i(t.u_degree()).i(t.v_degree()).i(t.nb_u_poles()).i(t.nb_v_poles());
    }
    l.raw(o.list());
    Ok(())
}

fn sections(o: &mut L, b: &FilletSurfBuilder) -> Result<()> {
    o.i(b.nb_surface()?);
    for i in 1..=b.nb_surface()? {
        let n = b.nb_section(i)?;
        o.i(n);
        for j in 1..=n {
            let t = b.section(i, j)?;
            let Curve::Trimmed(arc) = &*t else { panic!("a section is a trimmed curve") };
            let Curve::Circle(c) = &**arc.basis_curve() else { panic!("a section is a circle") };
            let c = c.circ();
            o.p(c.location()).v(&Vec3::from_dir(c.axis().direction())).n(c.radius());
            o.n(t.first_parameter()).n(t.last_parameter());
        }
    }
    Ok(())
}

fn surfaces(o: &mut L, ix: &Index, b: &FilletSurfBuilder) -> Result<()> {
    o.i(b.nb_surface()?);
    for i in 1..=b.nb_surface()? {
        surface(o, b.surface_fillet(i)?.as_ref())?;
        o.n(b.tol_app3d(i)?).i(ix.of(b.support_face1(i)?.as_shape())).i(ix.of(b.support_face2(i)?.as_shape()));
        o.curve(b.curve_on_face1(i)?.as_ref()).curve(b.curve_on_face2(i)?.as_ref());
        o.curve2d(b.pcurve_on_face1(i)?.as_ref()).curve2d(b.pcurve1_on_fillet(i)?.as_ref());
        o.curve2d(b.pcurve_on_face2(i)?.as_ref()).curve2d(b.pcurve2_on_fillet(i)?.as_ref());
    }
    Ok(())
}

fn fillet(brep: &Value, r: &Value, simul: bool) -> Result<Value> {
    let s = &read(brep);
    let ix = &Index::new(s);
    let m = map(s, ShapeEnum::Edge);
    let foreign = || {
        let e = occt_brepbuilder::MakeEdge::from_points(&Pnt::new(0.0, 0.0, 0.0), &Pnt::new(1.0, 0.0, 0.0)).unwrap();
        e.edge().unwrap().as_shape().clone()
    };
    let es: Vec<Shape> = occt_testkit::fs(&r["e"])
        .iter()
        .map(|&i| if i == 0.0 { foreign() } else { m.find_key(i as usize).clone() })
        .collect();
    let mut b = FilletSurfBuilder::new(s, &es, r["a"].as_f64().unwrap(), 1.0e-2, 1.0e-4, 1.0e-5)?;
    let mut o = L::new();
    o.i(b.is_done() as i32).i(b.status_error() as i32);
    if simul {
        b.simulate()?;
        o.i(b.is_done() as i32).i(b.status_error() as i32);
        o.t(|o| sections(o, &b));
        return Ok(o.list());
    }
    b.perform()?;
    o.i(b.is_done() as i32).i(b.status_error() as i32);
    o.t(|o| surfaces(o, ix, &b));
    for p in [b.first_parameter(), b.last_parameter()] {
        o.t(|o| {
            o.n(p?);
            Ok(())
        });
    }
    for s in [b.start_section_status(), b.end_section_status()] {
        o.t(|o| {
            o.i(s? as i32);
            Ok(())
        });
    }
    Ok(o.list())
}

fn run(name: &str) {
    let only = std::env::var("ONLY").unwrap_or_default();
    let mut t = Tally::default();
    let mut lost = std::collections::BTreeMap::<String, usize>::new();
    for c in occt_testkit::golden(name) {
        let body = c["name"].as_str().unwrap();
        if !only.is_empty() && body != only {
            continue;
        }
        for (n, r) in c["runs"].as_array().unwrap().iter().enumerate() {
            for (key, simul) in [("s", true), ("r", false)] {
                let y = &r[key];
                if y == &json!(["crash"]) || y == &json!(["hangs"]) {
                    *lost.entry(format!("OCCT {}", y[0])).or_default() += 1;
                    continue;
                }
                let what = format!("{body} {n} {key} {} {}", r["e"], r["a"]);
                match fillet(&c["brep"], r, simul) {
                    Err(Error::NotImplemented(f)) => *lost.entry(format!("not ported: {f}")).or_default() += 1,
                    Err(e) => t.check(|| format!("{what} ({e})"), &json!(["throw"]), y),
                    Ok(o) => t.check(|| what.clone(), &o, y),
                }
            }
        }
    }
    for (what, n) in &lost {
        println!("{what}: {n} runs");
    }
    t.finish(name);
}

#[test]
fn surfaces_of_fillets_on_a_body() {
    run("fillet_surf_small");
}

#[test]
#[ignore = "needs OCCT_GOLDENS"]
fn surfaces_of_fillets_on_all_bodies() {
    run("fillet_surf");
}
