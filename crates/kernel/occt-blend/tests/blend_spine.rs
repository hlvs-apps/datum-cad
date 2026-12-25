// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//
// SPDX-License-Identifier: LGPL-2.1-only WITH OCCT-exception-1.0

//! `ChFiDS_FilSpine` on chains of edges against `oracle/blend_spine.cpp`: lengths, points, tangent ends, the search for
//! edges and parameters, and the laws made of radii.

use std::sync::Arc;

use occt_blend::chfids::{ChFiDSElSpine, ChFiDSFilSpine, State};
use occt_blend::error::Result;
use occt_geomfill::law::LawFunction;
use occt_gp::XY;
use occt_testkit::{fs, golden, Agreement};
use occt_topo::top_abs::{Orientation, ShapeEnum};
use occt_topo::top_exp::{first_vertex, last_vertex, map_shapes};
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
        sp.spine
            .set_edges(Edge::try_from(edges.find_key(*i).oriented(or)).unwrap());
    }
    if closed {
        sp.spine.set_first_status(State::Closed);
        sp.spine.set_last_status(State::Closed);
    }
    sp.spine.load()?;
    let mut z = Vec::new();
    let total = sp.spine.last_parameter();
    z.extend([sp.spine.first_parameter(), total]);
    for i in 1..=count {
        z.extend([
            sp.spine.first_parameter_of(i)?,
            sp.spine.last_parameter_of(i)?,
            sp.spine.length(i)?,
        ]);
    }
    let ext = take();
    if !closed && ext > 0.5 {
        let (a, b) = (take(), take());
        sp.spine.set_first_tgt(a)?;
        sp.spine.set_last_tgt(b)?;
        sp.spine.set_first_parameter(-ext);
        sp.spine.set_last_parameter(total + ext);
    }
    let r = take();
    match c["n"].as_u64().unwrap() % 3 {
        0 => sp.spine.set_reference_param(r),
        1 => sp.spine.set_reference_index(1 + (r as usize) % count)?,
        _ => {}
    }
    for _ in 0..6 {
        let u = take();
        z.extend([sp.spine.index(u, true) as f64, sp.spine.index(u, false) as f64]);
        let p = sp.spine.value(u)?;
        z.extend([p.x(), p.y(), p.z()]);
        let (p, v1) = sp.spine.d1(u)?;
        z.extend([p.x(), p.y(), p.z(), v1.x(), v1.y(), v1.z()]);
        let (p, v1, v2) = sp.spine.d2(u)?;
        z.extend([p.x(), p.y(), p.z(), v1.x(), v1.y(), v1.z(), v2.x(), v2.y(), v2.z()]);
        if u > 0.0 && u < total {
            let q = sp.spine.parameter(u, true)?;
            let q2 = sp.spine.parameter(u, false)?;
            z.extend([q, q2, sp.spine.absc_u(q2)?]);
        }
    }
    sp.spine.unset_reference();
    for r in c["radii"].as_array().unwrap() {
        let r = fs(r);
        let (what, radius, place, e) = (r[0] as i32, r[1], r[2], r[3] as usize);
        let ed = sp.spine.edges(e)?.clone();
        match what {
            0 => sp.set_radius_const(radius)?,
            1 => sp.set_radius_on_edge(radius, &ed)?,
            2 => sp.set_radius_on_vertex(radius, &first_vertex(&ed, false))?,
            3 => sp.set_radius_xy(XY::new(place, radius), e)?,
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
    for i in 1..=count {
        z.push(f64::from(sp.is_constant_on_edge(i)? as u8));
    }
    z.push(f64::from(sp.is_constant() as u8));
    #[allow(clippy::arc_with_non_send_sync)]
    let raised = laws(&mut sp, Arc::new(el), a, b, &mut z).is_err();
    Ok((z, raised))
}

fn laws(sp: &mut ChFiDSFilSpine, el: Arc<ChFiDSElSpine>, a: f64, b: f64, z: &mut Vec<f64>) -> Result<()> {
    sp.append_el_spine(el.clone())?;
    sp.spine.set_split_done(true);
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
    sp.set_radius_xy(XY::new(0.37, 0.77), 1)?;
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

/// Chance sequences of calls (`oracle/blend_ops.cpp`): what the spine says after each of them.
fn ops(edges: &IndexedMapOfShape, c: &Value) -> Result<Vec<f64>> {
    let nan = f64::NAN;
    let flag = |b: bool| f64::from(b as u8);
    let used = fs(&c["edges"]);
    let n = used.len();
    let closed = c["closed"] == true;
    let mut sp = ChFiDSFilSpine::with_tol(occt_testkit::f(&c["tol"]));
    for k in &used {
        let or = if *k < 0.0 {
            Orientation::Reversed
        } else {
            Orientation::Forward
        };
        sp.spine
            .set_edges(Edge::try_from(edges.find_key(k.abs() as usize).oriented(or)).unwrap());
    }
    if closed {
        sp.spine.set_first_status(State::Closed);
        sp.spine.set_last_status(State::Closed);
    }
    sp.spine.load()?;
    let total = sp.spine.last_parameter();
    let mut z = Vec::new();
    let state = |sp: &ChFiDSFilSpine, z: &mut Vec<f64>| -> Result<()> {
        z.extend([
            sp.spine.first_parameter(),
            sp.spine.last_parameter(),
            sp.par_and_rad().len() as f64,
        ]);
        sp.par_and_rad().iter().for_each(|p| z.extend([p.x(), p.y()]));
        z.push(flag(sp.spine.split_done()));
        for i in 1..=n {
            z.push(flag(sp.is_constant_on_edge(i)?));
            z.push(sp.radius_on_index(i).unwrap_or(nan));
        }
        z.push(flag(sp.is_constant()));
        Ok(())
    };
    state(&sp, &mut z)?;
    let script = fs(&c["ops"]);
    let mut at = 0;
    let mut take = || {
        at += 1;
        script.get(at - 1).copied()
    };
    while let Some(op) = take() {
        let (op, r, x, e) = (op as i32, take().unwrap(), take().unwrap(), take().unwrap() as usize);
        let ed = sp.spine.edges(e)?.clone();
        let range = if matches!(op, 12 | 13) {
            [take().unwrap(), take().unwrap(), take().unwrap()]
        } else {
            [0.0; 3]
        };
        let mut stop = false;
        let mut one = || -> Result<()> {
            match op {
                0 => sp.set_radius_const(r)?,
                1 => sp.set_radius_on_edge(r, &ed)?,
                2 if x < 0.5 => sp.set_radius_on_vertex(r, &first_vertex(&ed, false))?,
                2 => sp.set_radius_on_vertex(r, &last_vertex(&ed, false))?,
                3 => sp.set_radius_xy(XY::new(x, r), e)?,
                4 => sp.unset_radius_on_edge(&ed)?,
                5 => sp.unset_radius_on_vertex(&first_vertex(&ed, false))?,
                6 => sp.reset(false),
                7 => sp.reset(true),
                8 | 9 if closed => {}
                8 => {
                    sp.spine.set_first_tgt(0.2 * r * total)?;
                    sp.spine.set_first_parameter(-r * total);
                }
                9 => {
                    sp.spine.set_last_tgt(total * (1.0 - 0.2 * r))?;
                    sp.spine.set_last_parameter(total * (1.0 + r));
                }
                10 if x < 0.5 => sp.spine.set_reference_param(x * total),
                10 => sp.spine.set_reference_index(e)?,
                11 => sp.spine.unset_reference(),
                14 => {
                    let s = &mut sp.spine;
                    z.extend([
                        s.index_of_edge(&ed) as f64,
                        s.absc_vertex(&last_vertex(&ed, false))?,
                        flag(s.is_closed()),
                        flag(s.is_periodic()),
                        flag(s.has_first_tgt()),
                        flag(s.has_last_tgt()),
                        s.resolution(r),
                    ]);
                    let u = s.parameter_on(e, s.first_parameter_of(e)? + x * s.length(e)?, r < 0.5)?;
                    z.push(u);
                    z.push(s.absc_u_on(u, e)?);
                    s.set_current(e)?;
                    z.push(s.curve_type() as i32 as f64);
                    let point = |z: &mut Vec<f64>, p: occt_gp::Pnt| z.extend([p.x(), p.y(), p.z()]);
                    let dir = |z: &mut Vec<f64>, d: occt_gp::Dir| z.extend([d.x(), d.y(), d.z()]);
                    if let Ok(l) = s.line() {
                        point(&mut z, *l.location());
                        dir(&mut z, *l.direction());
                    }
                    if let Ok(k) = s.circle() {
                        point(&mut z, *k.location());
                        dir(&mut z, *k.axis().direction());
                        dir(&mut z, *k.x_axis().direction());
                        z.push(k.radius());
                    }
                }
                _ => {
                    sp.reset(false);
                    let [a, b, per] = range;
                    let mut el = ChFiDSElSpine::new();
                    el.set_first_parameter(a);
                    el.set_last_parameter(b);
                    if per != 0.0 {
                        el.set_periodic(true);
                    }
                    #[allow(clippy::arc_with_non_send_sync)]
                    let el = Arc::new(el);
                    stop = true;
                    sp.append_el_spine(el.clone())?;
                    sp.spine.set_split_done(true);
                    stop = false;
                    let l = sp.law_mut(&el).unwrap();
                    z.push(l.laws().len() as f64);
                    for f in l.laws_mut() {
                        let (p, q) = f.bounds()?;
                        z.extend([p, q]);
                    }
                    for k in 0..=9 {
                        let (f, d, d2) = l.d2(a + (b - a) * f64::from(k) / 9.0)?;
                        z.extend([f, d, d2]);
                    }
                    let greatest = sp.max_rad_from_seq_and_laws()?;
                    z.push(greatest);
                    let l = sp.law_mut(&el).unwrap();
                    for q in [occt_geom::Shape::C0, occt_geom::Shape::C1, occt_geom::Shape::C2] {
                        let m = l.nb_intervals(q)?;
                        let mut t = vec![0.0; m as usize + 1];
                        l.intervals(&mut t, q)?;
                        z.push(f64::from(m));
                        z.extend(t);
                    }
                    match sp.change_law(&ed).and_then(|f| Ok(f.bounds()?)) {
                        Ok((p, q)) => z.extend([p, q]),
                        Err(_) => z.push(nan),
                    }
                }
            }
            Ok(())
        };
        if let Err(e) = one() {
            if std::env::var_os("BLEND_TRACE").is_some() {
                eprintln!("op {op}: {e}");
            }
            z.push(nan);
        }
        if stop {
            break;
        }
        state(&sp, &mut z)?;
        for _ in 0..2 {
            let u = take().unwrap();
            z.extend([sp.spine.index(u, true) as f64, sp.spine.index(u, false) as f64]);
            let p = sp.spine.value(u)?;
            z.extend([p.x(), p.y(), p.z()]);
            let (p, v1) = sp.spine.d1(u)?;
            z.extend([p.x(), p.y(), p.z(), v1.x(), v1.y(), v1.z()]);
            let (p, v1, v2) = sp.spine.d2(u)?;
            z.extend([p.x(), p.y(), p.z(), v1.x(), v1.y(), v1.z(), v2.x(), v2.y(), v2.z()]);
        }
    }
    Ok(z)
}

/// Several elementary spines with their laws (`oracle/blend_laws.cpp`), and radii that are changed when they are there.
fn pieces(edges: &IndexedMapOfShape, c: &Value, z: &mut Vec<f64>) -> Result<()> {
    let nan = f64::NAN;
    let used = fs(&c["edges"]);
    let mut sp = ChFiDSFilSpine::with_tol(1.0e-4);
    for k in &used {
        let or = if *k < 0.0 {
            Orientation::Reversed
        } else {
            Orientation::Forward
        };
        sp.spine
            .set_edges(Edge::try_from(edges.find_key(k.abs() as usize).oriented(or)).unwrap());
    }
    if c["closed"] == true {
        sp.spine.set_first_status(State::Closed);
        sp.spine.set_last_status(State::Closed);
    }
    sp.spine.load()?;
    let total = sp.spine.last_parameter();
    for r in fs(&c["radii"]).chunks(4) {
        let e = r[1] as usize;
        match r[0] as i32 {
            0 => sp.set_radius_const(r[2])?,
            1 => {
                let ed = sp.spine.edges(e)?.clone();
                sp.set_radius_on_edge(r[2], &ed)?;
            }
            _ => sp.set_radius_xy(XY::new(r[3], r[2]), e)?,
        }
    }
    if let [a, b] = fs(&c["ends"])[..] {
        sp.spine.set_first_tgt(0.0)?;
        sp.spine.set_last_tgt(total)?;
        sp.spine.set_first_parameter(-a);
        sp.spine.set_last_parameter(total + b);
    }
    if c["again"] == true {
        sp.reset(false);
    }
    let mut els = Vec::new();
    for p in fs(&c["pieces"]).chunks(3) {
        let mut el = ChFiDSElSpine::new();
        el.set_first_parameter(p[0]);
        el.set_last_parameter(p[1]);
        if p[2] != 0.0 {
            el.set_periodic(true);
        }
        #[allow(clippy::arc_with_non_send_sync)]
        els.push(Arc::new(el));
    }
    let tell = |sp: &mut ChFiDSFilSpine, z: &mut Vec<f64>| -> Result<()> {
        for el in &els {
            let (a, b) = (el.first_parameter(), el.last_parameter());
            let l = sp.law_mut(el).unwrap();
            z.push(l.laws().len() as f64);
            for f in l.laws_mut() {
                let (p, q) = f.bounds()?;
                z.extend([p, q]);
            }
            for k in 0..=6 {
                let (f, d, d2) = l.d2(a + (b - a) * f64::from(k) / 6.0)?;
                z.extend([f, d, d2]);
            }
        }
        z.push(sp.max_rad_from_seq_and_laws()?);
        Ok(())
    };
    for el in &els {
        sp.append_el_spine(el.clone())?;
    }
    sp.spine.set_split_done(true);
    tell(&mut sp, z)?;
    for i in 1..=used.len() {
        let ed = sp.spine.edges(i)?.clone();
        let h = sp.spine.el_spine_by_edge(&ed)?;
        let at = h.as_ref().and_then(|h| els.iter().rposition(|e| Arc::ptr_eq(e, h)));
        z.push(at.map_or(-1.0, |k| k as f64));
        if h.is_none() {
            continue;
        }
        match sp.change_law(&ed).and_then(|f| Ok(f.bounds()?)) {
            Ok((p, q)) => z.extend([p, q]),
            Err(_) => z.push(nan),
        }
    }
    z.push(sp.radius().unwrap_or(nan));
    for r in fs(&c["late"]).chunks(4) {
        let e = r[3] as usize;
        if r[0] != 0.0 {
            let v = first_vertex(sp.spine.edges(e)?, false);
            sp.set_radius_on_vertex(r[1], &v)?;
        } else {
            sp.set_radius_xy(XY::new(r[2], r[1]), e)?;
        }
        tell(&mut sp, z)?;
    }
    Ok(())
}

fn run_ops(file: &str) -> Vec<String> {
    let cases = golden(file);
    let mut edges = IndexedMapOfShape::new();
    let mut ag = Agreement::default();
    let mut wrong = Vec::new();
    let mut n = 0;
    for (i, c) in cases.iter().enumerate() {
        if c["kind"] == "solid" {
            let shape = occt_topo::brep_tools::read(c["brep"].as_str().unwrap()).unwrap().shape;
            edges = IndexedMapOfShape::new();
            map_shapes(&shape, ShapeEnum::Edge, &mut edges);
            continue;
        }
        n += 1;
        let r = std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| {
            if c["kind"] != "laws" {
                return ops(&edges, c);
            }
            let mut z = Vec::new();
            match (pieces(&edges, c, &mut z), c["raised"] == true) {
                (Err(e), false) => Err(e),
                (Ok(()), true) => Err(occt_blend::Error::Failure("no exception, OCCT has one")),
                _ => Ok(z),
            }
        }));
        let want = fs(&c["out"]);
        let name = format!("{file} #{i}");
        match r {
            Err(_) => wrong.push(format!("{name}: panic")),
            Ok(Err(e)) => wrong.push(format!("{name}: {e}")),
            Ok(Ok(z)) => {
                let same = |(a, b): (&f64, &f64)| a == b || (a.is_nan() && b.is_nan());
                if let Some(k) = (0..z.len().min(want.len())).find(|k| !same((&z[*k], &want[*k]))) {
                    wrong.push(format!("{name}: [{k}] {:e}, OCCT {:e}", z[k], want[k]));
                } else if z.len() != want.len() {
                    wrong.push(format!("{name}: {} numbers, OCCT {}", z.len(), want.len()));
                } else {
                    ag.check_all(&name, &z, &want);
                }
            }
        }
    }
    eprintln!(
        "{file}: {} of {} cases equal; {} of {} numbers",
        n - wrong.len(),
        n,
        ag.exact,
        ag.compared
    );
    wrong.iter().take(10).for_each(|w| eprintln!("  {w}"));
    wrong
}

#[test]
fn calls_in_any_order() {
    let wrong = run_ops("blend_ops");
    assert!(wrong.is_empty(), "{}", wrong[0]);
}

#[test]
fn closed_spine_with_a_very_short_edge() {
    let wrong = run_ops("blend_ops_short_edge");
    assert!(wrong.is_empty(), "{}", wrong[0]);
}

/// Contours in several pieces, and radii that change afterwards (`oracle/blend_laws.cpp`).
#[test]
fn laws_of_contours_in_pieces() {
    let wrong = run_ops("blend_laws");
    assert!(wrong.is_empty(), "{}", wrong[0]);
}

#[test]
#[ignore = "needs OCCT_GOLDENS"]
fn many_laws_of_contours_in_pieces() {
    let wrong = run_ops("blend_laws_all");
    assert!(wrong.is_empty(), "{}", wrong[0]);
}

/// The files of `oracle/blend_ops.cpp`: `BLEND_FILES` holds their paths without `.json`, separated by blanks.
#[test]
#[ignore = "needs BLEND_FILES"]
fn files_like_occt() {
    let files = std::env::var("BLEND_FILES").unwrap_or_default();
    let wrong: Vec<String> = files.split_whitespace().flat_map(run_ops).collect();
    assert!(wrong.is_empty(), "{} wrong, {}", wrong.len(), wrong[0]);
}
