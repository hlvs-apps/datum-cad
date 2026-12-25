// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//
// SPDX-License-Identifier: LGPL-2.1-only WITH OCCT-exception-1.0

//! `ChFiDS_FilSpine` on chains of edges against `oracle/blend_spine.cpp`: lengths, points, tangent ends, the search for
//! edges and parameters, and the laws made of radii.

use occt_blend::chfids::{ChFiDSElSpine, ChFiDSFilSpine, HElSpine, State};
use occt_blend::error::Result;
use occt_geomfill::law::LawFunction;
use occt_gp::XY;
use occt_testkit::{fs, golden, Agreement};
use occt_topo::top_abs::{Orientation, ShapeEnum};
use occt_topo::top_exp::{first_vertex, map_shapes};
use occt_topo::top_tools::IndexedMapOfShape;
use occt_topo::Edge;
use serde_json::Value;

/// The numbers of a case, and whether the laws raise.
fn numbers(edges: &IndexedMapOfShape, chain: &[(usize, bool)], c: &Value) -> Result<(Vec<f64>, bool)> {
    let script = fs(&c["script"]);
    let mut next = script.iter().copied();
    let mut take = || next.next().unwrap();
    let (closed, from, count, flip) = (take() != 0.0, take() as usize, take() as usize, take() != 0.0);
    let n = chain.len();
    let mut used: Vec<(usize, bool)> = (0..count).map(|i| chain[(from + i) % n]).collect();
    if flip {
        used.reverse();
        used.iter_mut().for_each(|u| u.1 = !u.1);
    }
    let mut sp = ChFiDSFilSpine::with_tol(1.0e-4);
    for (i, reversed) in &used {
        let or = if *reversed {
            Orientation::Reversed
        } else {
            Orientation::Forward
        };
        sp.set_edges(&Edge::try_from(edges.find_key(*i).oriented(or)).unwrap());
    }
    if closed {
        sp.set_first_status(State::Closed);
        sp.set_last_status(State::Closed);
    }
    sp.load()?;
    let mut z = Vec::new();
    let total = sp.last_parameter()?;
    z.extend([sp.first_parameter(), total]);
    for i in 1..=count as i32 {
        z.extend([
            sp.first_parameter_of(i)?,
            sp.last_parameter_of(i)?,
            sp.length(i)?,
        ]);
    }
    let ext = take();
    if !closed && ext > 0.5 {
        let (a, b) = (take(), take());
        sp.set_first_tgt(a)?;
        sp.set_last_tgt(b)?;
        sp.set_first_parameter(-ext);
        sp.set_last_parameter(total + ext);
    }
    let r = take();
    match c["n"].as_u64().unwrap() % 3 {
        0 => sp.set_reference_param(r)?,
        1 => sp.set_reference_index(1 + (r as i32) % count as i32)?,
        _ => {}
    }
    for _ in 0..6 {
        let u = take();
        z.extend([f64::from(sp.index(u, true)?), f64::from(sp.index(u, false)?)]);
        let p = sp.value(u)?;
        z.extend([p.x(), p.y(), p.z()]);
        let (p, v1) = sp.d1(u)?;
        z.extend([p.x(), p.y(), p.z(), v1.x(), v1.y(), v1.z()]);
        let (p, v1, v2) = sp.d2(u)?;
        z.extend([p.x(), p.y(), p.z(), v1.x(), v1.y(), v1.z(), v2.x(), v2.y(), v2.z()]);
        if u > 0.0 && u < total {
            let q = sp.parameter(u, true)?;
            let q2 = sp.parameter(u, false)?;
            z.extend([q, q2, sp.absc_u(q2)?]);
        }
    }
    sp.unset_reference();
    for r in c["radii"].as_array().unwrap() {
        let r = fs(r);
        let (what, radius, place, e) = (r[0] as i32, r[1], r[2], r[3] as i32);
        let ed = sp.edges(e)?.clone();
        match what {
            0 => sp.set_radius(radius)?,
            1 => sp.set_radius_on_edge(radius, &ed)?,
            2 => sp.set_radius_on_vertex(radius, &first_vertex(&ed, false))?,
            3 => sp.set_radius_at(&XY::new(place, radius), e)?,
            _ => sp.unset_radius_on_edge(&ed)?,
        }
    }
    let el_range = fs(&c["el"]);
    let (a, b) = (el_range[0], el_range[1]);
    let mut el = ChFiDSElSpine::new();
    el.set_first_parameter(a);
    el.set_last_parameter(b);
    if el_range[2] != 0.0 {
        el.set_periodic(true);
    }
    for i in 1..=count as i32 {
        z.push(f64::from(sp.is_constant_on_index(i)? as u8));
    }
    z.push(f64::from(sp.is_constant() as u8));
    let raised = laws(&mut sp, HElSpine::new(el), a, b, &mut z).is_err();
    Ok((z, raised))
}

fn laws(sp: &mut ChFiDSFilSpine, el: HElSpine, a: f64, b: f64, z: &mut Vec<f64>) -> Result<()> {
    sp.append_el_spine(&el)?;
    sp.set_split_done(true);
    let l = sp.law_mut(&el).unwrap();
    z.push(l.laws().len() as f64);
    for f in l.laws_mut() {
        let (x, y) = f.bounds()?;
        z.extend([x, y]);
    }
    for k in 0..=12 {
        let (f, d, d2) = l.d2(a + (b - a) * f64::from(k) / 12.0)?;
        z.extend([f, d, d2]);
    }
    z.push(sp.max_rad_from_seq_and_laws()?);
    sp.set_radius_at(&XY::new(0.37, 0.77), 1)?;
    let l = sp.law_mut(&el).unwrap();
    for k in 0..=5 {
        z.push(l.value(a + (b - a) * f64::from(k) / 5.0)?);
    }
    Ok(())
}

fn run(file: &str) {
    let mut ag = Agreement::default();
    let cases = golden(file);
    let shape = occt_topo::brep_tools::read(cases[0]["brep"].as_str().unwrap())
        .unwrap()
        .shape;
    let mut edges = IndexedMapOfShape::new();
    map_shapes(&shape, ShapeEnum::Edge, &mut edges);
    let ids = cases[0]["chain"]
        .as_array()
        .unwrap()
        .iter()
        .map(|v| v.as_u64().unwrap() as usize);
    let turned = cases[0]["reversed"]
        .as_array()
        .unwrap()
        .iter()
        .map(|v| v.as_bool().unwrap());
    let chain: Vec<(usize, bool)> = ids.zip(turned).collect();
    for (i, c) in cases.iter().enumerate().skip(1) {
        let mut c = c.clone();
        c["n"] = Value::from(i - 1);
        let (z, raised) = numbers(&edges, &chain, &c).unwrap_or_else(|e| panic!("#{i}: {e}"));
        assert_eq!(raised, c["raised"].as_bool().unwrap(), "#{i}: raised");
        ag.check_all(&format!("#{i}"), &z, &fs(&c["out"]));
    }
    ag.assert_within(file, 0);
}

#[test]
fn spines_and_laws() {
    run("blend_spine");
}

#[test]
#[ignore = "needs OCCT_GOLDENS"]
fn many_spines_and_laws() {
    run("blend_spine_all");
}
