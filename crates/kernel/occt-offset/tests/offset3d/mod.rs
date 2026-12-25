// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! What the tests of the 3D offset against OCCT share (`oracle/offset3d_common.hxx`).
#![allow(dead_code)]

use occt_topo::{top_exp, Builder, IndexedMapOfShape, Shape, ShapeEnum};
use serde_json::{json, Value};

pub fn read(v: &Value) -> Shape {
    occt_topo::brep_tools::read(v.as_str().unwrap()).unwrap().shape
}

pub fn map(s: &Shape, t: ShapeEnum) -> IndexedMapOfShape {
    let mut m = IndexedMapOfShape::new();
    top_exp::map_shapes(s, t, &mut m);
    m
}

/// Shapes as the oracle writes them: 4 * place in the list of all shapes of a body + orientation; -1 for a null shape,
/// -2 for one that is not there.
pub struct Index(pub IndexedMapOfShape);

impl Index {
    pub fn new(s: &Shape) -> Self {
        let mut m = IndexedMapOfShape::new();
        top_exp::map_shapes_all(s, &mut m, true, true);
        Self(m)
    }
    pub fn of(&self, s: &Shape) -> i64 {
        if s.is_null() {
            return -1;
        }
        match self.0.find_index(s) {
            0 => -2,
            i => 4 * i as i64 + s.orientation() as i64,
        }
    }
    pub fn list(&self, l: &[Shape]) -> Value {
        json!(l.iter().map(|s| self.of(s)).collect::<Vec<_>>())
    }
}

/// `BRepTools::Write`'s text of a shape, empty for a null one.
pub fn text(s: &Shape) -> String {
    if s.is_null() {
        String::new()
    } else {
        occt_shapediff::brep_write::write(s)
    }
}

pub fn compound(l: &[Shape]) -> Shape {
    let c = Builder.make_compound();
    for s in l {
        Builder.add(&c, s).unwrap();
    }
    c.into_shape()
}

/// A number as the oracle writes it.
pub fn num(x: f64) -> Value {
    if x.is_nan() {
        json!("nan")
    } else if x.is_infinite() {
        json!(if x > 0.0 { "inf" } else { "-inf" })
    } else {
        json!(x)
    }
}

pub fn nums(l: &[f64]) -> Value {
    Value::Array(l.iter().map(|&x| num(x)).collect())
}

/// Equal, whole numbers and numbers with a point alike.
pub fn same(a: &Value, b: &Value) -> bool {
    match (a, b) {
        (Value::Number(x), Value::Number(y)) => x.as_f64() == y.as_f64(),
        (Value::Array(x), Value::Array(y)) => x.len() == y.len() && x.iter().zip(y).all(|(x, y)| same(x, y)),
        _ => a == b,
    }
}

/// Counts what agrees and prints the first differences.
#[derive(Default)]
pub struct Tally {
    pub same: usize,
    /// Equal up to the last digits, for a reason that is written down where they are counted.
    pub near: usize,
    pub other: Vec<String>,
}

impl Tally {
    pub fn check(&mut self, what: String, port: &Value, occt: &Value) {
        if same(port, occt) {
            self.same += 1;
        } else {
            let cut = |v: &Value| v.to_string().chars().take(300).collect::<String>();
            self.other.push(format!("{what}\n   port {}\n   occt {}", cut(port), cut(occt)));
        }
    }
    pub fn finish(&self, name: &str) {
        let all = self.same + self.near + self.other.len();
        println!("{name}: {} of {all} agree, {} up to the last digits", self.same, self.near);
        for d in self.other.iter().take(20) {
            println!("  {d}");
        }
        assert!(self.other.is_empty(), "{name}: {} differ", self.other.len());
        assert!(self.same > 0);
    }
}

/// With `OCCT_DUMP` set to a folder, writes both texts there.
pub fn dump(name: &str, port: &str, occt: &str) {
    if let Some(d) = std::env::var_os("OCCT_DUMP") {
        let d = std::path::PathBuf::from(d);
        std::fs::write(d.join(format!("{name}.port.brep")), port).unwrap();
        std::fs::write(d.join(format!("{name}.occt.brep")), occt).unwrap();
    }
}

/// The same text up to numbers that differ by no more than `tol`.
pub fn near(a: &str, b: &str, tol: f64) -> bool {
    let (a, b): (Vec<&str>, Vec<&str>) = (a.split_whitespace().collect(), b.split_whitespace().collect());
    let same = |(x, y): (&&str, &&str)| {
        x == y || matches!((x.parse::<f64>(), y.parse::<f64>()), (Ok(x), Ok(y)) if (x - y).abs() <= tol * x.abs().max(1.0))
    };
    a.len() == b.len() && a.iter().zip(&b).all(same)
}
