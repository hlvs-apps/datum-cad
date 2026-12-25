// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
// Copyright (c) 1993-1999 Matra Datavision
// Copyright (c) 1999-2026 Open CASCADE SAS
//
// SPDX-License-Identifier: LGPL-2.1-only WITH OCCT-exception-1.0

//! `ChFi3d_PerformElSpine`, `ChFi3d_IsSmooth` and `ChFi3d_ApproxByC2` on smooth contours (`oracle/chfi3d_spine.cpp`).

use std::sync::Arc;

use occt_blend::chfids::{AnySpine, ChFiDSElSpine, ChFiDSSpine, HElSpine, HSpine, State};
use occt_fillet::chfi3d::builder_0 as b0;
use occt_fillet::Result;
use occt_geom::{Curve, CurveType, HCurve, Line, Shape as Cont, TrimmedCurve};
use occt_gp::Vec3;
use occt_topo::brep::tool as bt;
use occt_topo::{top_exp, topods, Edge, IndexedMapOfShape, Orientation, ShapeEnum};
use serde_json::Value;

use crate::common::{map, read, Tally, L};

struct Range {
    a: f64,
    b: f64,
    per: bool,
    cont: Cont,
    off: bool,
}

fn spine_of(es: &[Edge], closed: bool) -> Result<ChFiDSSpine> {
    let mut sp = ChFiDSSpine::with_tol(1.0e-4);
    for e in es {
        sp.set_edges(e);
        sp.set_offset_edges(e);
    }
    if closed {
        sp.set_first_status(State::Closed);
        sp.set_last_status(State::Closed);
    }
    sp.load()?;
    Ok(sp)
}

fn run_one(o: &mut L, es: &[Edge], closed: bool, g: &Range, f: f64, len: f64) -> Result<()> {
    let mut sp = spine_of(es, closed)?;
    let (wf, wl) = (f + g.a * len, f + g.b * len);
    if !closed {
        if g.a < 0.0 {
            sp.set_first_parameter(wf);
            sp.set_first_tgt(f)?;
        }
        if g.b > 1.0 {
            sp.set_last_parameter(wl);
            sp.set_last_tgt(f + len)?;
        }
    }
    let mut s = ChFiDSElSpine::new();
    s.set_first_parameter(wf);
    s.set_last_parameter(wl);
    s.set_periodic(g.per);
    let (p, v) = sp.d1(wf)?;
    s.set_first_point_and_tgt(p, v);
    let (p, v) = sp.d1(wl)?;
    s.set_last_point_and_tgt(p, v);
    let mut hes = HElSpine::new(s);
    b0::perform_el_spine(&mut hes, &mut HSpine::new(AnySpine::Spine(sp)), g.cont, 1.0e-4, g.off, None)?;
    let s = hes.get();
    o.n(s.first_parameter()).n(s.last_parameter()).i(s.nb_vertices());
    for k in 1..=s.nb_vertices() {
        let a = s.vertex_with_tangent(k)?;
        o.p(a.location()).v(&Vec3::from_dir(a.direction()));
    }
    match s.get_type() {
        CurveType::Line => {
            let c: HCurve = Arc::new(Curve::Line(Line::from_lin(&s.line()?)));
            o.curve(Some(&c));
        }
        CurveType::BSplineCurve => {
            o.curve(s.curve().curve());
        }
        t => {
            o.i(t.as_i32());
        }
    }
    Ok(())
}

fn body(t: &mut Tally, c: &Value, small: bool) {
    let name = c["name"].as_str().unwrap();
    let s = read(&c["brep"]);
    let mut all = IndexedMapOfShape::new();
    top_exp::map_shapes_all(&s, &mut all, true, true);
    for (i, r) in c["contours"].as_array().unwrap().iter().enumerate() {
        let es: Vec<Edge> = r[0]
            .as_array()
            .unwrap()
            .iter()
            .map(|x| {
                let x = x.as_i64().unwrap();
                let o = Orientation::from_i32((x % 4) as i32).unwrap();
                topods::edge(&all.find_key((x / 4) as usize).oriented(o)).unwrap()
            })
            .collect();
        let closed = r[1] == 1;
        let sp = spine_of(&es, closed).unwrap();
        let f = sp.first_parameter();
        let len = sp.last_parameter().unwrap() - f;
        let range = |a: f64, b: f64, per: bool, cont: Cont, off: bool| Range { a, b, per, cont, off };
        let mut rs = vec![range(0.0, 1.0, closed, Cont::C1, false)];
        if !small {
            rs.push(range(0.0, 1.0, closed, Cont::C3, true));
        }
        rs.push(range(0.3, 0.7, false, Cont::C1, false));
        if closed {
            rs.push(range(0.4, 1.2, false, Cont::C1, false));
        } else {
            rs.push(range(-0.2, 1.3, false, Cont::C1, false));
            rs.push(range(-0.05, 0.8, false, Cont::C3, false));
            rs.push(range(-0.4, -0.1, false, Cont::C1, false));
            rs.push(range(1.05, 1.5, false, Cont::C1, false));
            rs.push(range(-0.3, 0.0, false, Cont::C1, false));
            rs.push(range(1.0, 1.4, false, Cont::C1, false));
        }
        let mut runs = L::new();
        for g in &rs {
            runs.t(|o| run_one(o, &es, closed, g, f, len));
        }
        t.check_each(&format!("{name} contour {i} {} range", r[0]), &runs.list(), &r[2]);
    }

    let mut sm = L::new();
    let nb = c["smooth"].as_array().unwrap().len();
    for e in map(&s, ShapeEnum::Edge).iter() {
        let e = topods::edge(e).unwrap();
        if bt::degenerated(&e) || sm.0.len() == nb {
            continue;
        }
        let (c, f, l) = bt::curve_transformed(&e).unwrap();
        let c: HCurve = Arc::new(TrimmedCurve::with_defaults(c.unwrap(), f, l).unwrap().into());
        sm.t(|o| {
            o.b(b0::is_smooth(&c)?).curve(Some(&Arc::new(b0::approx_by_c2(&c)?.into())));
            Ok(())
        });
    }
    t.check_each(&format!("{name} smooth"), &sm.list(), &c["smooth"]);
}

fn run(golden: &str, small: bool) {
    let mut t = Tally::default();
    for c in occt_testkit::golden(golden) {
        body(&mut t, &c, small);
    }
    t.finish(golden);
}

#[test]
fn few_contours() {
    run("chfi3d_spine_small", true);
}

#[test]
#[ignore = "needs OCCT_GOLDENS"]
fn all_contours() {
    run("chfi3d_spine", false);
}
