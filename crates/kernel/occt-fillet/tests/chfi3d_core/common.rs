// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
// Copyright (c) 1993-1999 Matra Datavision
// Copyright (c) 1999-2026 Open CASCADE SAS
//
// SPDX-License-Identifier: LGPL-2.1-only WITH OCCT-exception-1.0

//! What the tests of `ChFi3d` against OCCT share (`oracle/chfi3d_common.hxx`).

use occt_bnd::BndBox;
use occt_fillet::{Error, Result};
use occt_geom::geom2d::{Curve2d, GeomCurve2d, HCurve2d};
use occt_geom::{Curve, GeomCurve, HCurve};
use occt_gp::{Pnt, Pnt2d, Vec2d, Vec3, XYZ};
use occt_topo::{top_exp, IndexedMapOfShape, Shape, ShapeEnum};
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
pub struct Index(IndexedMapOfShape);

impl Index {
    pub fn new(s: &Shape) -> Self {
        let mut m = IndexedMapOfShape::new();
        top_exp::map_shapes_all(s, &mut m, true, true);
        Self(m)
    }
    pub fn of(&self, s: &Shape) -> i32 {
        if s.is_null() {
            return -1;
        }
        match self.0.find_index(s) {
            0 => -2,
            i => 4 * i as i32 + s.orientation() as i32,
        }
    }
}

/// A list of values, as `L` of the oracle.
#[derive(Default)]
pub struct L(pub Vec<Value>);

impl L {
    pub fn new() -> Self {
        Self::default()
    }
    pub fn raw(&mut self, v: Value) -> &mut Self {
        self.0.push(v);
        self
    }
    pub fn n(&mut self, x: f64) -> &mut Self {
        let v = if x.is_nan() {
            json!("nan")
        } else if x.is_infinite() {
            json!(if x > 0.0 { "inf" } else { "-inf" })
        } else {
            json!(x)
        };
        self.raw(v)
    }
    pub fn i(&mut self, x: i32) -> &mut Self {
        self.raw(json!(x))
    }
    pub fn b(&mut self, x: bool) -> &mut Self {
        self.i(i32::from(x))
    }
    pub fn p(&mut self, x: &Pnt) -> &mut Self {
        self.n(x.x()).n(x.y()).n(x.z())
    }
    pub fn v(&mut self, x: &Vec3) -> &mut Self {
        self.n(x.x()).n(x.y()).n(x.z())
    }
    pub fn q(&mut self, x: &Pnt2d) -> &mut Self {
        self.n(x.x()).n(x.y())
    }
    pub fn w(&mut self, x: &Vec2d) -> &mut Self {
        self.n(x.x()).n(x.y())
    }
    /// What `f` writes, or `["throw"]`. A function that is not ported is a failure of the test.
    pub fn t(&mut self, f: impl FnOnce(&mut L) -> Result<()>) -> &mut Self {
        let mut l = L::new();
        match f(&mut l) {
            Ok(()) => self.raw(Value::Array(l.0)),
            Err(Error::NotImplemented(s)) => panic!("not ported: {s}"),
            Err(_) => self.raw(json!(["throw"])),
        }
    }
    pub fn list(self) -> Value {
        Value::Array(self.0)
    }
    pub fn curve(&mut self, c: Option<&HCurve>) -> &mut Self {
        let Some(c) = c else { return self.raw(Value::Null) };
        let mut o = L::new();
        let (a, b) = (c.first_parameter().max(-20.0), c.last_parameter().min(20.0));
        o.n(c.first_parameter()).n(c.last_parameter()).b(c.is_periodic());
        for k in 0..=6 {
            let d = c.d1(a + (b - a) * f64::from(k) / 6.0).unwrap();
            o.p(&d.p).v(&d.d1);
        }
        if let Curve::BSpline(s) = &**c {
            o.i(s.degree()).i(s.nb_knots()).b(s.is_rational());
            for (k, m) in s.knots().iter().zip(s.multiplicities()) {
                o.n(*k).i(*m);
            }
            for (p, w) in s.poles().iter().zip(s.weights()) {
                o.p(p).n(w);
            }
        }
        self.raw(o.list())
    }
    pub fn curve2d(&mut self, c: Option<&HCurve2d>) -> &mut Self {
        let Some(c) = c else { return self.raw(Value::Null) };
        let mut o = L::new();
        let (a, b) = (c.first_parameter().max(-20.0), c.last_parameter().min(20.0));
        o.n(c.first_parameter()).n(c.last_parameter()).b(c.is_periodic());
        for k in 0..=6 {
            let d = c.d1(a + (b - a) * f64::from(k) / 6.0).unwrap();
            o.q(&d.p).w(&d.d1);
        }
        if let Curve2d::BSpline(s) = &**c {
            o.i(s.degree()).i(s.nb_knots()).b(s.is_rational());
            for (k, m) in s.knots().iter().zip(s.multiplicities()) {
                o.n(*k).i(*m);
            }
            for (p, w) in s.poles().iter().zip(s.weights()) {
                o.q(p).n(w);
            }
        }
        self.raw(o.list())
    }
}

/// `oracle::Rng`: splitmix64.
pub struct Rng(pub u64);

impl Rng {
    pub fn next(&mut self) -> u64 {
        self.0 = self.0.wrapping_add(0x9E37_79B9_7F4A_7C15);
        let mut z = self.0;
        z = (z ^ (z >> 30)).wrapping_mul(0xBF58_476D_1CE4_E5B9);
        z = (z ^ (z >> 27)).wrapping_mul(0x94D0_49BB_1331_11EB);
        z ^ (z >> 31)
    }
    pub fn uniform(&mut self, a: f64, b: f64) -> f64 {
        a + (b - a) * ((self.next() >> 11) as f64 * (1.0 / 9007199254740992.0))
    }
    pub fn two(&mut self, a: f64) -> Pnt2d {
        let x = self.uniform(-a, a);
        Pnt2d::new(x, self.uniform(-a, a))
    }
    pub fn three(&mut self, a: f64) -> XYZ {
        let x = self.uniform(-a, a);
        let y = self.uniform(-a, a);
        XYZ::new(x, y, self.uniform(-a, a))
    }
}

pub fn a_box(o: &mut L, b: &BndBox) {
    match b.get() {
        Err(_) => {
            o.i(-1);
        }
        Ok((a, b, c, d, e, f)) => {
            for x in [a, b, c, d, e, f] {
                o.n(x);
            }
        }
    }
}

/// Counts what agrees and keeps the first differences.
#[derive(Default)]
pub struct Tally {
    same: usize,
    other: Vec<String>,
}

fn number(v: &Value) -> Option<f64> {
    v.as_f64().or_else(|| match v.as_str() {
        Some("inf") => Some(f64::INFINITY),
        Some("-inf") => Some(f64::NEG_INFINITY),
        Some("nan") => Some(f64::NAN),
        _ => None,
    })
}

/// The first place where two values differ, with the distance of two numbers in the last place.
pub fn difference(port: &Value, occt: &Value, at: &str) -> Option<String> {
    match (port, occt) {
        (Value::Array(x), Value::Array(y)) => {
            if let Some(d) =
                x.iter().zip(y).enumerate().find_map(|(i, (x, y))| difference(x, y, &format!("{at}[{i}]")))
            {
                return Some(d);
            }
            (x.len() != y.len()).then(|| format!("{at}: {} values, OCCT {}", x.len(), y.len()))
        }
        _ => match (number(port), number(occt)) {
            (Some(x), Some(y)) => {
                let u = occt_testkit::ulps(x, y);
                (u != 0).then(|| format!("{at}: port {x:e} occt {y:e}, {u} ulps"))
            }
            _ => (port != occt).then(|| format!("{at}: port {port} occt {occt}")),
        },
    }
}

/// Are two values equal to the last bit?
#[allow(dead_code)] // Not every program with this file asks.
pub fn equal(port: &Value, occt: &Value) -> bool {
    difference(port, occt, "").is_none()
}

/// How many numbers of a spline say where it lies, after which come its degree and the size of its tables. All of a list
/// that is no curve and no surface.
#[allow(dead_code)]
fn places(v: &[Value]) -> usize {
    match v.len() {
        12 if v[2] == 6 => 9,
        15 if v[2] == 6 => 12,
        20 if v[4] == 6 => 14,
        n => n,
    }
}

/// Are two values equal but for numbers that differ by less than a hundredth of a tolerance, and but for the degrees of
/// splines?
#[allow(dead_code)] // Not every program with this file asks.
pub fn nearly(port: &Value, occt: &Value) -> bool {
    match (port, occt) {
        (Value::Array(x), Value::Array(y)) => {
            x.len() == y.len() && x.iter().zip(y).take(places(x)).all(|(x, y)| nearly(x, y))
        }
        _ => match (port.as_f64(), occt.as_f64()) {
            (Some(x), Some(y)) => (x - y).abs() < 1.0e-6,
            _ => port == occt,
        },
    }
}

/// Runs a case that OCCT crashes in or does not end: here it must not panic, and it has to end.
#[allow(dead_code)] // Not every program with this file asks.
pub fn must_end(what: &str, f: impl FnOnce()) {
    let start = std::time::Instant::now();
    if std::panic::catch_unwind(std::panic::AssertUnwindSafe(f)).is_err() {
        panic!("{what}: a panic where OCCT crashes");
    }
    if start.elapsed().as_secs() > 60 {
        println!("{what}: {:?} where OCCT crashes or never ends", start.elapsed());
    }
}

/// What `f` makes of each case, in the order of the cases, on all processors.
#[allow(dead_code)] // Not every program with this file asks.
pub fn side_by_side<T: Send>(cases: &[Value], f: impl Fn(&Value) -> T + Sync) -> Vec<T> {
    let next = std::sync::atomic::AtomicUsize::new(0);
    let done = std::sync::Mutex::new(Vec::new());
    let threads = std::thread::available_parallelism().map_or(4, |n| n.get()).min(cases.len());
    std::thread::scope(|s| {
        for _ in 0..threads {
            s.spawn(|| loop {
                let i = next.fetch_add(1, std::sync::atomic::Ordering::Relaxed);
                let Some(c) = cases.get(i) else { break };
                let made = f(c);
                done.lock().unwrap().push((i, made));
            });
        }
    });
    let mut done = done.into_inner().unwrap();
    done.sort_by_key(|d| d.0);
    done.into_iter().map(|d| d.1).collect()
}

impl Tally {
    /// Adds what another one has counted.
    #[allow(dead_code)] // Not every program with this file asks.
    pub fn add(&mut self, other: Tally) {
        self.same += other.same;
        self.other.extend(other.other);
    }
    pub fn check(&mut self, what: impl Fn() -> String, port: &Value, occt: &Value) {
        match difference(port, occt, "") {
            None => self.same += 1,
            Some(d) => {
                let cut = |v: &Value| v.to_string().chars().take(400).collect::<String>();
                self.other.push(format!("{} {d}\n   port {}\n   occt {}", what(), cut(port), cut(occt)));
            }
        }
    }
    /// The members of two lists one by one.
    pub fn check_each(&mut self, what: &str, port: &Value, occt: &Value) {
        match (port, occt) {
            (Value::Array(x), Value::Array(y)) if x.len() == y.len() => {
                for (i, (x, y)) in x.iter().zip(y).enumerate() {
                    self.check(|| format!("{what} {i}"), x, y);
                }
            }
            _ => self.check(|| what.to_string(), port, occt),
        }
    }
    pub fn report(&self) {
        println!("{} of {} agree", self.same, self.same + self.other.len());
        for d in self.other.iter().take(40) {
            println!("  {d}");
        }
    }
    pub fn finish(&self, name: &str) {
        println!("{name}");
        self.report();
        assert!(self.other.is_empty(), "{name}: {} differ", self.other.len());
        assert!(self.same > 0);
    }
}
