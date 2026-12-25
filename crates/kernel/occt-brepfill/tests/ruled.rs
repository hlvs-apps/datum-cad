// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! `BRepFill::Face`, `BRepFill::Shell` and `BRepFill_CompatibleWires` against `oracle/check_sweeps_solids.cpp ruled`.

pub mod common;

use common::{check_valid, compare_shape, shape, Tally};
use occt_brepfill::brep_fill;
use occt_brepfill::compatible_wires::CompatibleWires;
use occt_brepfill::{Error, Result};
use occt_topo::topods::{self, Iterator as TIterator};
use occt_topo::{Builder, Shape};
use serde_json::Value;

pub fn run(c: &Value, t: &mut Tally) -> Result<()> {
    let name = c["name"].as_str().unwrap();
    let parts = || {
        let v: Vec<Shape> = TIterator::of(&shape(&c["both"])).collect();
        (v[0].clone(), v[1].clone())
    };
    let mut check = |key: &str, got: Result<Shape>| match (got, c.get(key).and_then(Value::as_str), c.get(format!("{key}_error")).and_then(Value::as_str)) {
        (Ok(s), Some(w), _) => {
            t.add(name, key, compare_shape(&format!("{name}.{key}"), &s, w));
            check_valid(t, name, key, &s, &c[format!("{key}_valid")]);
        }
        (Ok(s), None, None) if s.is_null() => {}
        (Err(_), None, Some(_)) => {}
        (g, _, e) => t.fail(name, key, &format!("{:?}; OCCT: {e:?}", g.map(|_| "a shape").map_err(|e| e.to_string()))),
    };
    let (a, b) = parts();
    if name.ends_with("-edges") {
        check("face", brep_fill::face(&topods::edge(&a)?, &topods::edge(&b)?).map(|f| f.into_shape()));
        return Ok(());
    }
    let (p, q) = (topods::wire(&a)?, topods::wire(&b)?);
    let same = || -> Result<Shape> {
        let mut w = CompatibleWires::from_sections(&[p.clone(), q.clone()]);
        w.perform(c["rotation"].as_bool().unwrap())?;
        if !w.is_done() {
            return Err(Error::NotDone("BRepFill_CompatibleWires"));
        }
        let all = Builder.make_compound();
        w.shapes().iter().try_for_each(|s| Builder.add(&all, s))?;
        Ok(all.into_shape())
    };
    check("compatible", same());
    if TIterator::of(&a).count() == TIterator::of(&b).count() {
        check("shell", brep_fill::shell(&p, &q).map(|s| s.into_shape()));
    }
    Ok(())
}
