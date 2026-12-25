// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! `BRepOffsetAPI_MakePipeShell` against `oracle/brepfill_pipeshell.cpp`.

pub mod common;

use common::{check_valid, compare_shape, count, selected, shape, sub_shape, wire, Tally};
use occt_brepfill::api::MakePipeShell;
use occt_brepfill::{Result, TransitionMode, TypeOfContact};
use occt_geomfill::law::{LawFunc, LawInterpol, LawLinear, LawS};
use occt_gp::{Ax2, Dir, Pnt, Pnt2d};
use occt_testkit::{f, fa, fs};
use occt_topo::top_abs::ShapeEnum;
use occt_topo::topods::{self, Iterator as TIterator, Shape};
use serde_json::Value;

fn law(l: &[f64]) -> LawFunc {
    match l[0] as i32 {
        0 => LawFunc::Linear(LawLinear::with_values(l[1], l[2], l[3], l[4])),
        1 => LawFunc::BSpFunc(LawS::build(l[1], l[2], l[3], l[4]).unwrap()),
        _ => {
            let p: Vec<Pnt2d> = l[2..].chunks(2).map(|c| Pnt2d::new(c[0], c[1])).collect();
            LawFunc::BSpFunc(LawInterpol::build(&p, l[1] != 0.0).unwrap())
        }
    }
}

pub struct Inputs {
    pub spine: topods::Wire,
    pub other: Shape,
    pub sections: Vec<Shape>,
}

pub fn inputs(c: &Value) -> Inputs {
    let sections = c["sections"].as_array().unwrap().iter().map(|s| shape(&s["shape"])).collect();
    if c.get("both").is_some() {
        let both = shape(&c["both"]);
        let mut it = TIterator::of(&both);
        let spine = topods::wire(it.value()).unwrap();
        it.next();
        return Inputs { spine, other: it.value().clone(), sections };
    }
    Inputs { spine: wire(&c["spine"]), other: shape(&c["other"]), sections }
}

pub fn set_up(c: &Value, i: &Inputs) -> Result<MakePipeShell> {
    let mut mk = MakePipeShell::new(&i.spine);
    let dir = |k: &str| fa::<3>(&c[k]);
    match c["mode"].as_str().unwrap() {
        "corrected" => mk.set_mode_frenet(false)?,
        "frenet" => mk.set_mode_frenet(true)?,
        "discrete" => mk.set_discrete_mode()?,
        "fixed" => {
            let a = fa::<9>(&c["ax"]);
            let ax = Ax2::new(Pnt::new(a[0], a[1], a[2]), Dir::new(a[3], a[4], a[5]).unwrap(), Dir::new(a[6], a[7], a[8]).unwrap()).unwrap();
            mk.set_mode_fixed(&ax)?;
        }
        "binormal" => {
            let d = dir("dir");
            mk.set_mode_binormal(&Dir::new(d[0], d[1], d[2]).unwrap())?;
        }
        "support" => {
            let ok = mk.set_mode_support(&i.other)?;
            assert_eq!(Some(ok), c["support_ok"].as_bool());
        }
        "aux" => {
            let contact = [TypeOfContact::NoContact, TypeOfContact::Contact, TypeOfContact::ContactOnBorder][c["contact"].as_u64().unwrap() as usize];
            mk.set_mode_auxiliary_spine(&topods::wire(&i.other).unwrap(), c["equivalence"].as_bool().unwrap(), contact)?;
        }
        _ => {}
    }
    let int = |k: &str| c.get(k).and_then(Value::as_i64).unwrap_or(0) as i32;
    match c.get("transition").and_then(Value::as_i64) {
        Some(0) => mk.set_transition_mode(TransitionMode::Modified),
        Some(1) => mk.set_transition_mode(TransitionMode::Right),
        Some(2) => mk.set_transition_mode(TransitionMode::Round),
        _ => {}
    }
    if int("degree") > 0 {
        mk.set_max_degree(int("degree"));
    }
    if int("segments") > 0 {
        mk.set_max_segments(int("segments"));
    }
    if c.get("c1").and_then(Value::as_bool) == Some(true) {
        mk.set_force_approx_c1(true);
    }
    let tol = c.get("tol").map(fs).unwrap_or_default();
    if tol.len() == 3 {
        mk.set_tolerance(tol[0], tol[1], tol[2]);
    }
    let l = c.get("law").map(fs).unwrap_or_default();
    for (s, shape) in c["sections"].as_array().unwrap().iter().zip(&i.sections) {
        let at = s["vertex"].as_u64().unwrap() as usize;
        let (ct, cr) = (s["contact"].as_bool().unwrap(), s["correction"].as_bool().unwrap());
        let v = if at > 0 { topods::vertex(&sub_shape(i.spine.as_shape(), ShapeEnum::Vertex, at)).unwrap() } else { Default::default() };
        match (l.is_empty(), at > 0) {
            (false, false) => mk.set_law(shape, law(&l), ct, cr)?,
            (false, true) => mk.set_law_at(shape, law(&l), &v, ct, cr)?,
            (true, false) => mk.add(shape, ct, cr)?,
            (true, true) => mk.add_at(shape, &v, ct, cr)?,
        }
    }
    Ok(mk)
}


pub fn run(c: &Value, t: &mut Tally) -> Result<()> {
    let name = c["name"].as_str().unwrap();
    let i = inputs(c);
    let n = c.get("simulate").and_then(Value::as_i64).unwrap_or(0) as i32;
    if let Some(want) = c.get("simulated").and_then(Value::as_array) {
        let got = set_up(c, &i)?.simulate(n)?;
        if got.len() != want.len() {
            t.fail(name, "simulated", &format!("{} sections, OCCT {}", got.len(), want.len()));
        }
        for (k, (g, w)) in got.iter().zip(want).enumerate() {
            t.add(name, &format!("simulated {k}"), compare_shape(&format!("{name}.sim{k}"), g, w.as_str().unwrap()));
        }
    }
    let mut mk = set_up(c, &i)?;
    mk.build()?;
    let (done, status) = (mk.is_done(), mk.get_status() as i64);
    if !done && c.get("error").is_some() {
        return Err(occt_brepfill::Error::NotDone("BRepOffsetAPI_MakePipeShell"));
    }
    if c["done"].as_bool() != Some(done) || c["status"].as_i64() != Some(status) {
        t.fail(name, "outcome", &format!("done {done} status {status}, OCCT {} {} {}", c["done"], c["status"], c["error"]));
        return Ok(());
    }
    if !done {
        t.cases += 1;
        t.text += 1;
        return Ok(());
    }
    let (e, w) = (mk.error_on_surface(), f(&c["err"]));
    if e != w {
        println!("{name}: error on surface {e:e}, OCCT {w:e}");
    }
    t.add(name, "shell", compare_shape(&format!("{name}.shell"), mk.shape(), c["shell"].as_str().unwrap()));
    for (k, s) in [("first", mk.first_shape()), ("last", mk.last_shape())] {
        match c.get(k).and_then(Value::as_str) {
            Some(w) => t.add(name, k, compare_shape(&format!("{name}.{k}"), s, w)),
            None if c.get(k).is_some() && !s.is_null() => t.fail(name, k, "OCCT has none"),
            None => {}
        }
    }
    check_valid(t, name, "shell", mk.shape(), &c["shell_valid"]);
    if let Some(h) = c.get("history").and_then(Value::as_array) {
        let mut k = 0;
        for s in [i.spine.as_shape(), &i.sections[0]] {
            for ty in [ShapeEnum::Edge, ShapeEnum::Vertex] {
                for q in 1..=count(s, ty) {
                    let got = mk.generated(&sub_shape(s, ty, q));
                    let want = h[k].as_array().unwrap();
                    if got.len() != want.len() {
                        t.fail(name, &format!("history {k}"), &format!("{} shapes, OCCT {}", got.len(), want.len()));
                    }
                    for (g, w) in got.iter().zip(want) {
                        t.add(name, &format!("history {k}"), compare_shape(&format!("{name}.h{k}"), g, w.as_str().unwrap()));
                    }
                    k += 1;
                }
            }
        }
    }
    let solid = mk.make_solid()?;
    if c["solid_ok"].as_bool() != Some(solid) {
        t.fail(name, "solid", &format!("{solid}, OCCT {}", c["solid_ok"]));
    } else if solid {
        t.add(name, "solid", compare_shape(&format!("{name}.solid"), mk.shape(), c["solid"].as_str().unwrap()));
        check_valid(t, name, "solid", mk.shape(), &c["solid_valid"]);
    }
    Ok(())
}

fn all(golden: &str) -> Tally {
    let mut t = Tally::default();
    for c in occt_testkit::golden(golden) {
        let name = c["name"].as_str().unwrap();
        if !selected(name) {
            continue;
        }
        match (run(&c, &mut t), c.get("error").and_then(Value::as_str)) {
            (Ok(()), None) => {}
            (Ok(()), Some(w)) => t.fail(name, "outcome", &format!("no error, OCCT: {w}")),
            (Err(e), _) if e.to_string().contains("NotImplemented") => t.fail(name, "missing", &e.to_string()),
            (Err(_), Some(_)) => {
                t.cases += 1;
                t.text += 1;
            }
            // OCCT gives a status where the port gives the reason.
            (Err(_), None) if c["done"].as_bool() == Some(false) => {
                t.cases += 1;
                t.text += 1;
            }
            (Err(e), None) => t.fail(name, "error", &e.to_string()),
        }
    }
    t.print();
    t
}

#[test]
#[ignore = "needs OCCT_GOLDENS"]
fn what_datum_calls() {
    assert!(all("brepfill_pipeshell_datum").bad.is_empty());
}

#[test]
#[ignore = "needs OCCT_GOLDENS"]
fn every_mode() {
    assert!(all("brepfill_pipeshell_modes").bad.is_empty());
}

#[test]
#[ignore = "needs OCCT_GOLDENS"]
fn corners() {
    assert!(all("brepfill_pipeshell_corners").bad.is_empty());
}
