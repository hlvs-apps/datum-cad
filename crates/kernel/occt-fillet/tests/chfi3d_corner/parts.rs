// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
// Copyright (c) 1993-1999 Matra Datavision
// Copyright (c) 1999-2026 Open CASCADE SAS
//
// SPDX-License-Identifier: LGPL-2.1-only WITH OCCT-exception-1.0

//! The static functions of `ChFi3d_Builder_C1.cxx` and `ChFi3d_Builder_C2.cxx` one by one, against
//! `oracle/chfi3d_corner_parts.cpp`: the ends of the lines of fillets, moved to every edge and face at the vertex.

use std::collections::BTreeSet;

use occt_blend::chfids::{ChFiDSCommonPoint, ChFiDSFaceInterference, ErrorStatus};
use occt_brepadaptor::{BRepAdaptorCurve2d, BRepAdaptorSurface, SurfaceAdaptor};
use occt_geom::{Geom2dAdaptorCurve, GeomAdaptorCurve, GeomAdaptorSurface, GeomSurface};
use occt_gp::{precision, Pnt2d};
use occt_topo::brep::tool as brep_tool;
use occt_topo::{topods, Edge, Shape, ShapeEnum};
use occt_topopebrep::ds::HDataStructure;
use serde_json::{json, Value};

use super::common::{difference, map, read, Rng, Tally, L};
use crate::chfi3d::builder_0::there;
use crate::chfi3d::builder_c1::{
    compute_curve2d, curve_in_ds, extend_surface, inters_update_on_same, is_shrink, recadre, recale, update_curves,
    update_edge, update_surface_curve,
};
use crate::chfi3d::builder_c2::{reduce_curve, reduce_surfaces};
use crate::chfi3d::{FilBuilder, FilletShape};
use crate::error::Result;

/// What an `Update` leaves: its answer, the end of the line and the common point.
fn after(o: &mut L, ok: bool, fi: &ChFiDSFaceInterference, cp: &ChFiDSCommonPoint, first: bool) -> Result<()> {
    o.b(ok).n(fi.parameter(first)).b(cp.is_on_arc()).p(cp.point());
    if cp.is_on_arc() {
        o.n(cp.parameter_on_arc()?);
    }
    Ok(())
}

/// Is a surface cut out of one with a period?
fn is_cut(s: &SurfaceAdaptor) -> Result<bool> {
    let u = s.is_u_periodic()? && s.last_u_parameter() - s.first_u_parameter() < s.u_period()? - precision::p_confusion();
    let v = s.is_v_periodic()? && s.last_v_parameter() - s.first_v_parameter() < s.v_period()? - precision::p_confusion();
    Ok(u || v)
}

/// `on_cut` gets the places in the answer of the projections onto a face that is cut out of a surface with a period.
fn ends(o: &mut L, b: &FilBuilder, turn: &mut i64, on_cut: &mut BTreeSet<usize>) -> Result<()> {
    let hds = b.hds();
    let ds = hds.ds();
    for st in &b.my_list_stripe {
        let st = st.get();
        let seq = st.set_of_surf_data();
        if seq.is_empty() {
            continue;
        }
        for first in [true, false] {
            let spine = st.spine().unwrap().get();
            let v = if first { spine.first_vertex() } else { spine.last_vertex() }?;
            if v.is_null() {
                continue;
            }
            let sd = if first { seq.first() } else { seq.last() }.unwrap().get();
            let gs: SurfaceAdaptor =
                GeomAdaptorSurface::new(&there(ds.surface(sd.surf()).surface().cloned(), "surface")?)?.into();
            let mut es: Vec<Edge> = Vec::new();
            for e in b.my_ve_map.find_from_key(&v)? {
                let e = topods::edge(e)?;
                if !brep_tool::degenerated(&e) && !es.iter().any(|x| x.is_same(&e)) {
                    es.push(e);
                }
            }
            for s in [1, 2] {
                let (fi0, cp0) = (sd.interference(s), sd.vertex(first, s));
                let Some(on_surf) = fi0.p_curve_on_surf() else { continue };
                let fop = hds.shape(sd.index(s), true);
                for e in &es {
                    for f in b.my_ef_map.find_from_key(e)? {
                        let f = topods::face(f)?;
                        let k = *turn;
                        *turn += 1;
                        if k % 5 == 4 && is_cut(&BRepAdaptorSurface::new(&f, true)?.to_surface())? {
                            on_cut.insert(o.0.len());
                        }
                        o.t(|q| {
                            let fb = BRepAdaptorSurface::new(&f, true)?.to_surface();
                            let pc = BRepAdaptorCurve2d::new(e, &f)?.into();
                            let (mut fi, mut cp, mut uv) = (fi0.clone(), cp0.clone(), Pnt2d::default());
                            let mut w = fi.parameter(first);
                            let mut par = brep_tool::parameter(&v, e)?;
                            let line = curve_in_ds(ds, fi.line_index())?;
                            q.i((k % 5) as i32);
                            match k % 5 {
                                0 => {
                                    let tol = if k % 2 == 1 { 10.0 } else { 1.0e-3 };
                                    let ok = update_curves(
                                        &fb, &pc, &gs, &mut fi, &mut cp, &mut uv, first, &mut par, &mut w, tol,
                                    )?;
                                    after(q, ok, &fi, &cp, first)?;
                                    q.q(&uv).n(par).n(w);
                                }
                                1 => {
                                    let ct = GeomAdaptorCurve::new(&line)?.into();
                                    let ok = update_surface_curve(&fb, &ct, &mut fi, &mut cp, &mut uv, first, &mut w)?;
                                    after(q, ok, &fi, &cp, first)?;
                                    q.q(&uv).n(w);
                                }
                                2 => {
                                    let ok = update_edge(&fb, &pc, &gs, &mut fi, &mut cp, first)?;
                                    after(q, ok, &fi, &cp, first)?;
                                }
                                3 => {
                                    if fop.is_null() || fop.shape_type() != ShapeEnum::Face {
                                        return Ok(());
                                    }
                                    let ok = inters_update_on_same(
                                        &gs, &fb, &line, &topods::face(&fop)?, &f, e, &v, first, 0.5, &mut fi, &mut cp,
                                        &mut uv, &mut w,
                                    )?;
                                    after(q, ok, &fi, &cp, first)?;
                                    q.q(&uv).n(w);
                                }
                                _ => {
                                    let mut c = None;
                                    compute_curve2d(&line, &f, &mut c)?;
                                    q.curve2d(c.as_ref());
                                }
                            }
                            Ok(())
                        });
                    }
                }
                // Does the line stay at one parameter of the fillet?
                let on = Geom2dAdaptorCurve::new(on_surf)?;
                let (f, l) = (fi0.first_parameter(), fi0.last_parameter());
                let at = on.value(f)?;
                for tol in [1.0e-9, 1.0e-4, 0.5] {
                    o.b(is_shrink(&on, f, l, at.x(), true, tol)?);
                    o.b(is_shrink(&on, f, l, at.y(), false, tol)?);
                    o.b(is_shrink(&on, f, l, at.y() + 0.01, false, tol)?);
                }
            }
        }
    }
    Ok(())
}

fn faces(o: &mut L, s: &Shape, g: &mut Rng) -> Result<()> {
    // The parameter that says which half stays.
    let half = |i: usize| if i % 2 == 1 { 0.0 } else { 1.0 };
    for (i, f) in map(s, ShapeEnum::Face).iter().enumerate() {
        let f = topods::face(f)?;
        o.t(|q| {
            let bs = BRepAdaptorSurface::new(&f, true)?;
            for k in 0..4 {
                let x: [f64; 4] = std::array::from_fn(|_| g.uniform(-7.0, 7.0));
                let (mut a, mut c) = (Pnt2d::new(x[0], x[1]), Pnt2d::new(x[2], x[3]));
                recale(&bs, &mut a, &mut c, k % 2 == 1)?;
                q.q(&a).q(&c);
            }
            let mut s = there(brep_tool::surface_transformed(&f)?, "BRep_Tool::Surface")?;
            let (mut h1, mut h2) = (GeomAdaptorSurface::new(&s)?, GeomAdaptorSurface::new(&s)?);
            reduce_surfaces(half(i + 1), 0.5, &mut h1, &mut h2)?;
            for h in [h1, h2] {
                q.n(h.first_u_parameter()).n(h.last_u_parameter()).n(h.first_v_parameter()).n(h.last_v_parameter());
            }
            let mut prol = false;
            extend_surface(&mut s, &mut prol)?;
            q.b(prol);
            if prol {
                let (u0, u1, v0, v1) = s.bounds();
                q.n(u0).n(u1).n(v0).n(v1);
                for t in [0.0, 0.31, 0.5, 0.87, 1.0] {
                    q.p(&s.value(u0 + (u1 - u0) * t, v0 + (v1 - v0) * (1.0 - t))?);
                }
            }
            Ok(())
        });
    }
    for (i, e) in map(s, ShapeEnum::Edge).iter().enumerate() {
        let (Some(c), u0, u1) = brep_tool::curve_transformed(&topods::edge(e)?)? else { continue };
        let mut h = GeomAdaptorCurve::with_bounds(&c, u0, u1)?;
        reduce_curve(half(i + 1), 0.5, &mut h)?;
        o.n(h.first_parameter()).n(h.last_parameter());
    }
    Ok(())
}

fn run(name: &str) {
    let only = std::env::var("ONLY").unwrap_or_default();
    let mut t = Tally::default();
    let (mut crashes, mut whole) = (0, 0);
    for c in occt_testkit::golden(name) {
        if let Some(rec) = c.get("recadre") {
            for r in rec.as_array().unwrap().chunks(6) {
                let x: Vec<f64> = r.iter().map(|x| x.as_f64().unwrap()).collect();
                let port = [true, false].map(|first| recadre(x[0], x[1], first, x[2], x[3]));
                t.check(|| "recadre".into(), &json!(port), &json!([x[4], x[5]]));
            }
            continue;
        }
        let body = c["name"].as_str().unwrap();
        if !only.is_empty() && body != only {
            continue;
        }
        for r in c["ends"].as_array().unwrap() {
            if r[3] == "crash" {
                crashes += 1;
                continue;
            }
            let s = read(&c["brep"]);
            let e = map(&s, ShapeEnum::Edge).find_key(r[0].as_u64().unwrap() as usize).clone();
            let mut turn = r[2].as_i64().unwrap();
            let mut on_cut = BTreeSet::new();
            let mut o = L::new();
            o.t(|q| {
                let mut b = FilBuilder::new(&s, FilletShape::Rational, 1.0e-2);
                b.add(r[1].as_f64().unwrap(), &topods::edge(&e)?)?;
                if b.nb_elements() == 0 {
                    return Ok(());
                }
                b.update_tolesp()?;
                b.reset()?;
                b.my_ds = HDataStructure::new();
                b.done = true;
                for st in &b.my_list_stripe.clone() {
                    st.get().spine().unwrap().change(|s| s.set_error_status(ErrorStatus::Ok));
                    b.perform_set_of_surf(&mut st.clone(), false)?;
                }
                if b.done {
                    ends(q, &b, &mut turn, &mut on_cut)?;
                }
                Ok(())
            });
            let what = format!("{body} edge {} radius {}", r[0], r[1]);
            let (Value::Array(port), Value::Array(occt)) = (&mut o.0[0], &r[3]) else { unreachable!() };
            for &i in &on_cut {
                if let Some(d) = occt.get(i).and_then(|occt| difference(&port[i], occt, "")) {
                    whole += 1;
                    if std::env::var_os("SHOW_ERRORS").is_some() {
                        println!("{what} {i}: {d}");
                    }
                    port[i] = occt[i].clone();
                }
            }
            t.check_each(&what, &o.0[0], &r[3]);
        }
        let mut o = L::new();
        faces(&mut o, &read(&c["brep"]), &mut Rng(c["seed"].as_str().unwrap().parse().unwrap())).unwrap();
        t.check_each(&format!("{body} faces"), &Value::Array(o.0), &c["faces"][0]);
    }
    println!("OCCT crashes at {crashes} edges");
    if whole > 0 {
        println!("{whole} lines on faces cut out of a periodic surface are projected whole: `has_seam` in DEPARTURES.md");
    }
    t.finish(name);
}

#[test]
fn the_parts_on_a_few_bodies() {
    run("chfi3d_corner_parts_small");
}

#[test]
#[ignore = "needs OCCT_GOLDENS"]
fn the_parts_on_all_bodies() {
    run("chfi3d_corner_parts");
}
