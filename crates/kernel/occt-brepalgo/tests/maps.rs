// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! `AsDes` and `Image` against OCCT under random calls (`oracle/brepalgo_maps.cpp`).

use occt_brepalgo::{AsDes, Image};
use occt_brepbuilder::MakeEdge;
use occt_gp::Pnt;
use occt_testkit::golden;
use occt_topo::{Builder, Orientation, Shape, ShapeEnum};
use serde_json::{json, Value};

/// The edges of the oracle, and shapes written as 2 * edge + (1 if reversed).
struct Edges(Vec<Shape>);

impl Edges {
    fn new() -> Self {
        let edge = |i: i32| {
            let x = f64::from(i);
            MakeEdge::from_points(&Pnt::new(x, 0.0, 0.0), &Pnt::new(x, 1.0, 0.0)).unwrap().edge().unwrap().clone()
        };
        Self((0..8).map(|i| edge(i).into_shape()).collect())
    }
    fn shape(&self, i: &Value) -> Shape {
        let i = i.as_u64().unwrap() as usize;
        if i % 2 == 1 {
            self.0[i / 2].reversed()
        } else {
            self.0[i / 2].clone()
        }
    }
    fn list(&self, l: &Value) -> Vec<Shape> {
        l.as_array().unwrap().iter().map(|i| self.shape(i)).collect()
    }
    fn text(&self, l: &[Shape]) -> Value {
        let index = |s: &Shape| {
            let i = self.0.iter().position(|e| e.is_same(s)).unwrap();
            2 * i + usize::from(s.orientation() == Orientation::Reversed)
        };
        json!(l.iter().map(index).collect::<Vec<_>>())
    }
}

fn cases(kind: &str) -> Vec<Value> {
    golden("brepalgo_maps").into_iter().filter(|c| c["kind"] == kind).collect()
}

#[test]
fn as_des() {
    let e = Edges::new();
    let mut calls = 0;
    for (n, case) in cases("asdes").iter().enumerate() {
        let m = AsDes::new();
        for (k, op) in case["ops"].as_array().unwrap().iter().enumerate() {
            let (a, b, l) = (e.shape(&op[1]), e.shape(&op[2]), e.list(&op[3]));
            let mut common = Vec::new();
            let mut failed = false;
            match op[0].as_i64().unwrap() {
                1 => m.add_list(&a, &l),
                2 | 3 => m.replace(&a, &b),
                4 => failed = m.remove(&a).is_err(),
                5 => assert_eq!(m.has_common_descendant(&a, &b, &mut common), op[5][0] != json!([])),
                6 => m.clear(),
                _ => m.add(&a, &b),
            }
            let mut dump = vec![e.text(&common)];
            for s in &e.0 {
                dump.extend([e.text(&m.ascendant(s)), e.text(&m.descendant(s))]);
            }
            assert_eq!((json!(failed), json!(dump)), (op[4].clone(), op[5].clone()), "case {n} call {k}: {op}");
            calls += 1;
        }
    }
    assert_eq!(calls, 1000);
}

#[test]
fn image() {
    let e = Edges::new();
    let mut calls = 0;
    for (n, case) in cases("image").iter().enumerate() {
        let mut m = Image::new();
        for (k, op) in case["ops"].as_array().unwrap().iter().enumerate() {
            let (a, b, l) = (e.shape(&op[1]), e.shape(&op[2]), e.list(&op[3]));
            let result = match op[0].as_i64().unwrap() {
                0 => {
                    m.set_root(&a);
                    Ok(())
                }
                1 => m.bind(&a, &b),
                2 => m.bind_list(&a, &l),
                3 => m.add(&a, &b),
                4 => m.add_list(&a, &l),
                5 => m.remove(&a),
                6 => {
                    m.remove_root(&a);
                    Ok(())
                }
                7 => m.replace_root(&a, &b),
                8 => {
                    let co = Builder.make_compound();
                    l.iter().for_each(|s| Builder.add(&co, s).unwrap());
                    m.filter(&co, ShapeEnum::Edge)
                }
                _ => m.compact(),
            };
            let mut dump = vec![e.text(m.roots())];
            for s in &e.0 {
                let mut last = Vec::new();
                m.last_image(s, &mut last);
                let image = if m.has_image(s) { m.image(s) } else { Vec::new() };
                let (from, root) = if m.is_image(s) {
                    (vec![m.image_from(s).unwrap().clone()], vec![m.root(s).unwrap().clone()])
                } else {
                    Default::default()
                };
                dump.extend([e.text(&image), e.text(&last), e.text(&from), e.text(&root)]);
            }
            assert_eq!((json!(result.is_err()), json!(dump)), (op[4].clone(), op[5].clone()), "case {n} call {k}: {op}");
            calls += 1;
        }
    }
    assert_eq!(calls, 1280);
}
