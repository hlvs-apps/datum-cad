// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
// Copyright (c) 1993-1999 Matra Datavision
// Copyright (c) 1999-2026 Open CASCADE SAS
//
// SPDX-License-Identifier: LGPL-2.1-only WITH OCCT-exception-1.0

//! `ChFi3d_Builder::PerformSetOfSurf` against OCCT (`oracle/chfi3d_stripe.cpp`): the surfaces of a fillet along the contour
//! of every edge of every body, before the corners, and the geometry they leave in the data structure.

use occt_blend::chfids::{ChFiDSCommonPoint, ChFiDSFaceInterference, ErrorStatus, HStripe};
use occt_geom::{GeomSurface, HSurface, Surface};
use occt_gp::XY;
use occt_topo::brep::tool as bt;
use occt_topo::{topods, ShapeEnum};
use occt_topopebrep::ds::HDataStructure;
use serde_json::Value;

use super::common::{map, read, Index, Tally, L};
use crate::chfi3d::{FilBuilder, FilletShape};
use crate::error::{Error, Result};

fn surface(l: &mut L, s: Option<&HSurface>) -> Result<()> {
    let Some(s) = s else {
        l.raw(Value::Null);
        return Ok(());
    };
    let mut o = L::new();
    let (a, b, c, d) = s.bounds();
    o.n(a).n(b).n(c).n(d);
    let (a, b, c, d) = (a.max(-20.0), b.min(20.0), c.max(-20.0), d.min(20.0));
    for i in 0..=2 {
        for j in 0..=2 {
            let p = s.d1(a + (b - a) * f64::from(i) / 2.0, c + (d - c) * f64::from(j) / 2.0)?;
            o.p(&p.p).v(&p.d1u).v(&p.d1v);
        }
    }
    if let Surface::BSpline(z) = &**s {
        o.i(z.u_degree()).i(z.v_degree()).i(z.nb_u_poles()).i(z.nb_v_poles()).i(z.nb_u_knots()).i(z.nb_v_knots());
        o.b(z.is_u_rational()).b(z.is_v_rational());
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

fn interference(l: &mut L, f: &ChFiDSFaceInterference) {
    let mut o = L::new();
    o.n(f.first_parameter()).n(f.last_parameter()).i(f.line_index()).i(f.transition() as i32);
    o.curve2d(f.p_curve_on_face()).curve2d(f.p_curve_on_surf());
    l.raw(o.list());
}

fn stripe(ix: &Index, b: &FilBuilder, st: &HStripe, simul: bool) -> Result<Value> {
    let mut r = L::new();
    let st = st.get();
    let sp = st.spine().unwrap().get();
    r.b(b.done).i(b.badstripes.len() as i32).i(sp.error_status() as i32);
    r.i(sp.first_status() as i32).i(sp.last_status() as i32).n(sp.first_parameter()).n(sp.last_parameter()?);
    for e in sp.el_spines() {
        let e = e.get();
        let mut o = L::new();
        o.n(e.first_parameter()).n(e.last_parameter()).b(e.is_periodic());
        r.raw(o.list());
    }
    r.i(st.choix()).i(st.orientation_on_s(1) as i32).i(st.orientation_on_s(2) as i32).i(st.solid_index());
    for f in [true, false] {
        let (u, v) = if st.curve(f) == 0 { (0.0, 0.0) } else { st.parameters(f) };
        r.i(st.curve(f)).n(u).n(v).i(st.index_point(f, 1)).i(st.index_point(f, 2));
        r.curve2d(if st.curve(f) == 0 { None } else { st.p_curve(f) });
    }
    for d in st.set_of_surf_data() {
        let d = d.get();
        let mut o = L::new();
        o.i(d.index_of_s1()).i(d.index_of_s2()).i(d.index_of_c1()).i(d.index_of_c2()).i(d.surf());
        o.i(d.orientation() as i32).b(d.twist_on_s1()).b(d.twist_on_s2());
        o.n(d.first_spine_param()).n(d.last_spine_param()).n(d.first_extension_value()).n(d.last_extension_value());
        interference(&mut o, d.interference_on_s1());
        interference(&mut o, d.interference_on_s2());
        for f in [true, false] {
            for s in [1, 2] {
                point(&mut o, ix, d.vertex(f, s))?;
            }
        }
        if simul {
            o.i(d.simul().map_or(-1, |c| c.len() as i32));
            for c in d.simul().iter().flat_map(|c| c.iter()) {
                let (ci, u, v) = c.get_circ();
                let ci = ci.unwrap_or_default();
                o.p(ci.location()).n(ci.radius()).n(u).n(v);
            }
        }
        r.raw(o.list());
    }
    let hds = b.hds();
    let ds = hds.ds();
    r.i(ds.nb_surfaces()).i(ds.nb_curves()).i(ds.nb_points()).i(ds.nb_shapes());
    for i in 1..=ds.nb_surfaces() {
        let s = ds.surface(i);
        r.n(s.tolerance());
        surface(&mut r, s.surface())?;
    }
    for i in 1..=ds.nb_curves() {
        let c = ds.curve(i);
        r.n(c.tolerance()).curve(c.curve());
    }
    for i in 1..=ds.nb_points() {
        let p = ds.point(i)?;
        r.n(p.tolerance()).p(p.point());
    }
    for i in 1..=ds.nb_shapes() {
        r.i(ix.of(&ds.shape(i, true)));
    }
    for j in 1..=sp.nb_edges() {
        if let Some(li) = b.my_evi_map.seek(sp.edges(j)?) {
            let mut o = L::new();
            for &i in li {
                o.i(i);
            }
            r.raw(o.list());
        }
    }
    Ok(r.list())
}

/// The fillet of one edge up to its corners: a small radius, a larger one, one that changes, the
/// first two simulated, a large one, and the second one with a surface in the middle that is said to be twisted, for the
/// filling between its neighbors. `i` is the place of the edge, from 1.
fn fillet(o: &mut L, ix: &Index, s: &occt_topo::Shape, e: &occt_topo::Edge, i: usize, k: i32) -> Result<()> {
    let shape = match k {
        1 => FilletShape::QuasiAngular,
        2 => FilletShape::Polynomial,
        _ => FilletShape::Rational,
    };
    let mut b = FilBuilder::new(s, shape, 1.0e-2);
    let radius = match k {
        1 | 4 | 6 => 2.5,
        5 => 5.0,
        _ => 0.5,
    };
    b.add(radius, e)?;
    let simul = k == 3 || k == 4;
    o.i(b.nb_elements());
    if b.nb_elements() == 0 {
        return Ok(());
    }
    if k == 2 {
        b.set_radius(&XY::new(0.0, 0.5), 1, 1)?;
        b.set_radius(&XY::new(1.0, 1.5), 1, 1)?;
    }
    b.reset()?;
    b.my_ds = HDataStructure::new();
    b.done = true;
    let mut st = b.my_list_stripe[0].clone();
    let sp = st.get().spine().unwrap().clone();
    o.t(|q| {
        b.fill_vertices()?;
        q.n(sp.get().first_parameter()).n(sp.get().last_parameter()?);
        Ok(())
    });
    sp.change(|s| s.set_error_status(ErrorStatus::Ok));
    let mut made = b.perform_set_of_surf(&mut st, simul);
    if k == 6 && made.is_ok() {
        let seq = st.get().set_of_surf_data().to_vec();
        if seq.len() < 3 {
            return Ok(());
        }
        let length = |j: usize| seq[j].get().last_spine_param() - seq[j].get().first_spine_param();
        let mut m = 1;
        for j in 2..seq.len() - 1 {
            if length(j) < length(m) {
                m = j;
            }
        }
        seq[m].change(|d| {
            d.set_twist_on_s1(i % 3 != 1);
            d.set_twist_on_s2(i % 3 != 0);
        });
        sp.change(|s| s.change_el_spines().clear());
        made = b.perform_set_of_kgen(&mut st, false);
    }
    match made {
        Err(Error::NotImplemented(e)) => return Err(Error::NotImplemented(e)),
        Err(e) => {
            if std::env::var_os("SHOW_ERRORS").is_some() {
                eprintln!("{e}");
            }
            b.badstripes.push(st.clone());
            b.done = true;
            if sp.get().error_status() == ErrorStatus::Ok {
                sp.change(|s| s.set_error_status(ErrorStatus::Error));
            }
        }
        Ok(()) => {}
    }
    if !b.done {
        b.badstripes.push(st.clone());
    }
    b.done = b.badstripes.is_empty();
    o.raw(stripe(ix, &b, &st, simul)?);
    Ok(())
}

fn run(name: &str, step: usize) {
    let mut t = Tally::default();
    let only = std::env::var("ONLY").unwrap_or_default();
    // What cannot be compared: OCCT crashes, hangs or gives surfaces of numbers that are none, or a part has no port.
    let mut left_out = Vec::new();
    for c in occt_testkit::golden(name) {
        let body = c["name"].as_str().unwrap();
        if !only.is_empty() && body != only {
            continue;
        }
        let s = read(&c["brep"]);
        let ix = Index::new(&s);
        let mut theirs = c["stripes"].as_array().unwrap().iter();
        let es = map(&s, ShapeEnum::Edge);
        let step = if es.extent() > 100 { 29 } else { step };
        for (i, e) in es.iter().enumerate().step_by(step) {
            let e = topods::edge(e).unwrap();
            if bt::degenerated(&e) {
                continue;
            }
            for k in 0..7 {
                let y = theirs.next().unwrap();
                let what = format!("{body} edge {} way {k}", i + 1);
                let mut o = L::new();
                match fillet(&mut o, &ix, &s, &e, i + 1, k) {
                    Err(Error::NotImplemented(f)) => left_out.push(format!("{what}: not ported: {f}")),
                    _ if y == &serde_json::json!(["crash"]) || y == &serde_json::json!(["hangs"]) => {
                        left_out.push(format!("{what}: OCCT {y}"))
                    }
                    Err(e) => t.check(|| format!("{what} ({e})"), &serde_json::json!(["throw"]), y),
                    Ok(()) => {
                        let o = o.list();
                        if y.to_string().contains("\"nan\"") {
                            let ours = o.to_string().contains("\"nan\"");
                            left_out.push(format!("{what}: OCCT gives NaN, the port too: {ours}"));
                        } else {
                            t.check(|| what.clone(), &o, y);
                        }
                    }
                }
            }
        }
        assert!(theirs.next().is_none(), "{body}");
    }
    for n in &left_out {
        println!("{n}");
    }
    t.finish(name);
}

#[test]
fn the_stripes_of_a_few_bodies() {
    run("chfi3d_stripe_small", 5);
}

#[test]
#[ignore = "needs OCCT_GOLDENS"]
fn the_stripes_of_all_bodies() {
    run("chfi3d_stripe", 1);
}
