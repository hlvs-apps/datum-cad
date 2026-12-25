// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! The history of `BRepOffsetAPI_MakeThickSolid` and `BRepOffsetAPI_MakeOffsetShape` against OCCT
//! (`oracle/offset3d_api.cpp`).

mod offset3d;

use occt_offset::{JoinType, MakeOffsetShape, MakeThickSolid, OffsetMode, Result};
use occt_testkit::golden;
use occt_topo::{topods, Shape, ShapeEnum};
use offset3d::{map, read, text, Index, Tally};
use serde_json::{json, Value};

/// Both classes, behind one name.
enum Made {
    Thick(MakeThickSolid),
    Offset(MakeOffsetShape),
}

impl Made {
    fn new(s: &Shape, r: &Value) -> Result<Self> {
        let o = r["o"].as_f64().unwrap();
        if r["t"] == 0 {
            let mut m = MakeOffsetShape::new();
            m.perform_by_join(s, o, 1e-3, OffsetMode::Skin, false, false, JoinType::Arc, false)?;
            return Ok(Self::Offset(m));
        }
        let closing = topods::face(&map(s, ShapeEnum::Face)[r["c"].as_u64().unwrap() as usize])?;
        let mut m = MakeThickSolid::new();
        m.make_thick_solid_by_join(s, &[closing], o, 1e-3, OffsetMode::Skin, false, false, JoinType::Arc, false)?;
        Ok(Self::Thick(m))
    }
    fn shape(&self) -> Option<Shape> {
        match self {
            Self::Thick(m) => m.is_done().then(|| m.shape().clone()),
            Self::Offset(m) => m.is_done().then(|| m.shape().clone()),
        }
    }
    fn generated(&mut self, s: &Shape) -> Result<Vec<Shape>> {
        match self {
            Self::Thick(m) => m.generated(s),
            Self::Offset(m) => m.generated(s),
        }
        .map(<[Shape]>::to_vec)
    }
    fn modified(&mut self, s: &Shape) -> Vec<Shape> {
        match self {
            Self::Thick(m) => m.modified(s),
            Self::Offset(m) => m.modified(s),
        }
        .to_vec()
    }
    fn is_deleted(&mut self, s: &Shape) -> Result<bool> {
        match self {
            Self::Thick(m) => m.is_deleted(s),
            Self::Offset(m) => m.is_deleted(s),
        }
    }
}

fn compare(golden_name: &str) {
    let mut t = Tally::default();
    let mut other_order = 0;
    for c in golden(golden_name) {
        for r in c["runs"].as_array().unwrap() {
            let what = format!("{} o{} t{} c{}", c["name"], r["o"], r["t"], r["c"]);
            if r["s"] == "crash" {
                continue;
            }
            let s = read(&c["in"]);
            // The offset gives edges of the body other vertices.
            let from = Index::new(&s);
            let mut m = match Made::new(&s, r) {
                Ok(m) => m,
                Err(e) => {
                    t.check(format!("{what}: {e}"), &json!("x"), &r["s"]);
                    continue;
                }
            };
            let Some(shape) = m.shape() else {
                t.check(format!("{what}: not done"), &json!("n"), &r["s"]);
                continue;
            };
            // The order of the faces depends on addresses in OCCT: `offset3d_make.rs` compares those results.
            if json!(text(&shape)) != r["s"] {
                other_order += 1;
                continue;
            }
            if shape.is_null() {
                continue;
            }
            let to = Index::new(&shape);
            for (i, x) in from.0.iter().enumerate() {
                let g = m.generated(x).map_or(json!("x"), |l| to.list(&l));
                // OCCT's list for shapes without an image can name a face as made from itself (DEPARTURES.md).
                let own = |v: &Value| v.as_array().is_some_and(|l| l.iter().all(|v| v.as_i64().unwrap() / 4 == to.of(x) / 4));
                if g != json!([]) || !own(&r["g"][i]) {
                    t.check(format!("{what} generated {i}"), &g, &r["g"][i]);
                }
                t.check(format!("{what} modified {i}"), &to.list(&m.modified(x)), &r["h"][i]);
                let d = m.is_deleted(x).map_or(json!("x"), |d| json!(i32::from(d)));
                t.check(format!("{what} deleted {i}"), &d, &r["d"][i]);
            }
        }
    }
    println!("{other_order} results in another order");
    t.finish("history of the API");
}

#[test]
#[ignore = "needs OCCT_GOLDENS"]
fn history_of_the_api() {
    compare("offset3d_api");
}

/// The bodies of `oracle/offset3d_check.cpp`.
#[test]
#[ignore = "needs OCCT_GOLDENS"]
fn history_of_other_bodies() {
    compare("offset3d_check_api");
}
