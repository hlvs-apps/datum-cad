// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! Reads the figures of oracle/gcc_common.hxx and writes answers in the same order.

#![allow(dead_code)]

use occt_gcc::{Bisec, Error, Position, QualifiedCirc, QualifiedLin, Result};
use occt_geom::geom2d::{
    BSplineCurve2d, BezierCurve2d, Circle2d, Curve2d, Ellipse2d, Hyperbola2d, Line2d, OffsetCurve2d, Parabola2d,
};
use occt_geom::Geom2dAdaptorCurve;
use occt_gp::{Ax22d, Ax2d, Circ2d, Dir2d, Elips2d, Hypr2d, Lin2d, Parab2d, Pnt2d, XY};
use serde_json::Value;
use std::sync::Arc;

/// What an accessor that throws writes.
const THROWN: f64 = -9e99;
/// A number OCCT never wrote; the golden has "u" or, for a qualifier, this.
const UNWRITTEN: f64 = -5e99;

pub struct In<'a> {
    v: &'a [Value],
    i: usize,
}

impl<'a> In<'a> {
    pub fn new(v: &'a Value) -> In<'a> {
        In {
            v: v.as_array().unwrap(),
            i: 0,
        }
    }
    pub fn num(&mut self) -> f64 {
        self.i += 1;
        occt_testkit::f(&self.v[self.i - 1])
    }
    pub fn pnt(&mut self) -> Pnt2d {
        let x = self.num();
        Pnt2d::new(x, self.num())
    }
    pub fn dir(&mut self) -> Dir2d {
        let x = self.num();
        Dir2d::from_xy_unchecked(XY::new(x, self.num()))
    }
    pub fn lin(&mut self) -> Lin2d {
        let p = self.pnt();
        Lin2d::new(p, self.dir())
    }
    pub fn circ(&mut self) -> Circ2d {
        let p = self.pnt();
        let d = self.dir();
        let sense = self.num() != 0.0;
        Circ2d::from_parts_unchecked(Ax22d::from_ax2d(&Ax2d::new(p, d), sense), self.num())
    }
    pub fn qual(&mut self) -> Position {
        use Position::*;
        [Unqualified, Enclosing, Enclosed, Outside, NoQualifier][self.num() as usize]
    }
    pub fn qcirc(&mut self) -> QualifiedCirc {
        let c = self.circ();
        QualifiedCirc::new(c, self.qual())
    }
    pub fn qlin(&mut self) -> QualifiedLin {
        let c = self.lin();
        QualifiedLin::new(c, self.qual())
    }
    fn nums(&mut self, n: usize) -> Vec<f64> {
        (0..n).map(|_| self.num()).collect()
    }
    fn weights(&mut self) -> Vec<f64> {
        let n = self.num() as usize;
        self.nums(n)
    }
    /// What a curve of oracle/gcc_geom2d.cpp is made of.
    fn basis(&mut self) -> Curve2d {
        let kind = self.num() as i32;
        if kind == 0 {
            return Curve2d::Line(Line2d::from_lin2d(&self.lin()));
        }
        if matches!(kind, 1 | 2 | 5 | 6) {
            let p = self.pnt();
            let x = self.dir();
            let a = Ax22d::from_parts_unchecked(p, x, self.dir());
            let r = self.num();
            return match kind {
                1 => Curve2d::Circle(Circle2d::from_ax22d(a, r).unwrap()),
                2 => Curve2d::Ellipse(Ellipse2d::from_ax22d(a, r, self.num()).unwrap()),
                5 => Curve2d::Hyperbola(Hyperbola2d::from_ax22d(a, r, self.num()).unwrap()),
                _ => Curve2d::Parabola(Parabola2d::from_ax22d(a, r).unwrap()),
            };
        }
        if kind == 7 {
            let distance = self.num();
            return Curve2d::Offset(OffsetCurve2d::new(Arc::new(self.basis()), distance, false).unwrap());
        }
        let n = self.num() as usize;
        let poles: Vec<Pnt2d> = (0..n).map(|_| self.pnt()).collect();
        let weights = self.weights();
        if kind == 4 {
            return Curve2d::Bezier(if weights.is_empty() {
                BezierCurve2d::new(poles).unwrap()
            } else {
                BezierCurve2d::new_rational(poles, &weights).unwrap()
            });
        }
        let n = self.num() as usize;
        let knots = self.nums(n);
        let mults = self.nums(n).iter().map(|&m| m as i32).collect();
        let degree = self.num() as i32;
        let periodic = kind == 8;
        Curve2d::BSpline(if weights.is_empty() {
            BSplineCurve2d::new(poles, knots, mults, degree, periodic).unwrap()
        } else {
            BSplineCurve2d::new_rational(poles, weights, knots, mults, degree, periodic).unwrap()
        })
    }
    /// A curve of oracle/gcc_geom2d.cpp.
    pub fn curve(&mut self) -> Geom2dAdaptorCurve {
        let (first, last) = (self.num(), self.num());
        Geom2dAdaptorCurve::with_bounds(&Arc::new(self.basis()), first, last).unwrap()
    }
    /// A curve and its qualifier.
    pub fn qcurve(&mut self) -> (Geom2dAdaptorCurve, Position) {
        let c = self.curve();
        (c, self.qual())
    }
}

/// What can be written as numbers.
pub trait Put {
    fn put(&self, v: &mut Vec<f64>);
}
macro_rules! put {
    ($($ty:ty: |$s:ident| [$($e:expr),*];)*) => {
        $(impl Put for $ty {
            fn put(&self, v: &mut Vec<f64>) {
                let $s = self;
                $($e.put(v);)*
            }
        })*
    };
}
impl Put for f64 {
    fn put(&self, v: &mut Vec<f64>) {
        v.push(*self);
    }
}
put! {
    bool: |s| [if *s { 1.0 } else { 0.0 }];
    i32: |s| [*s as f64];
    Position: |s| [*s as i32];
    Pnt2d: |s| [s.x(), s.y()];
    Dir2d: |s| [s.x(), s.y()];
    Lin2d: |s| [*s.location(), *s.direction()];
    Ax22d: |s| [*s.location(), *s.x_direction(), *s.y_direction()];
    Circ2d: |s| [*s.position(), s.radius()];
    Elips2d: |s| [*s.axis(), s.major_radius(), s.minor_radius()];
    Hypr2d: |s| [*s.axis(), s.major_radius(), s.minor_radius()];
    Parab2d: |s| [*s.axis(), s.focal()];
}
impl Put for Bisec {
    fn put(&self, v: &mut Vec<f64>) {
        (self.arc_type() as i32).put(v);
        match self {
            Bisec::Line(x) => x.put(v),
            Bisec::Circle(x) => x.put(v),
            Bisec::Ellipse(x) => x.put(v),
            Bisec::Hyperbola(x) => x.put(v),
            Bisec::Parabola(x) => x.put(v),
            Bisec::Point(x) => x.put(v),
        }
    }
}
impl<A: Put, B: Put> Put for (A, B) {
    fn put(&self, v: &mut Vec<f64>) {
        self.0.put(v);
        self.1.put(v);
    }
}
impl<A: Put, B: Put, C: Put> Put for (A, B, C) {
    fn put(&self, v: &mut Vec<f64>) {
        self.0.put(v);
        self.1.put(v);
        self.2.put(v);
    }
}
impl<T: Put> Put for Result<T> {
    fn put(&self, v: &mut Vec<f64>) {
        match self {
            Ok(x) => x.put(v),
            Err(_) => v.push(THROWN),
        }
    }
}

/// Writes the answer of an algorithm.
macro_rules! answer {
    ($v:ident, $s:ident, $($accessor:ident)*) => {{
        $s.is_done().put(&mut $v);
        $s.nb_solutions().put(&mut $v);
        for i in 1..=$s.nb_solutions().unwrap_or(0) {
            $($s.$accessor(i).put(&mut $v);)*
        }
        Ok($v)
    }};
}
pub(crate) use answer;

fn exception(e: &Error) -> &'static str {
    match e {
        Error::BadQualifier => "GccEnt_BadQualifier",
        Error::NotDone => "StdFail_NotDone",
        Error::NegativeValue => "Standard_NegativeValue",
        Error::OutOfRange => "Standard_OutOfRange",
        Error::Construction => "Standard_ConstructionError",
        Error::NotImplemented => "Standard_NotImplemented",
        Error::NoSolution => "GccAna_NoSolution",
        Error::IsParallel => "Geom2dGcc_IsParallel",
        Error::Dimension => "Standard_DimensionError",
        Error::Failure => "Standard_Failure",
        Error::Gp(occt_gp::Error::VectorWithNullMagnitude(_)) => "gp_VectorWithNullMagnitude",
        Error::Geom(occt_geom::Error::UndefinedDerivative) => "Geom2d_UndefinedDerivative",
        _ => "other",
    }
}

type Solve = fn(&str, &mut In) -> Result<Vec<f64>>;

/// The answer on a thread of its own, or what happened instead of one. A thread that hangs is left behind.
fn limited(solve: Solve, name: &str, input: &Value) -> std::result::Result<Result<Vec<f64>>, &'static str> {
    let (send, receive) = std::sync::mpsc::channel();
    let (name, input) = (name.to_string(), input.clone());
    std::thread::spawn(move || send.send(solve(&name, &mut In::new(&input))));
    receive
        .recv_timeout(std::time::Duration::from_secs(20))
        .map_err(|e| match e {
            std::sync::mpsc::RecvTimeoutError::Timeout => "takes more than 20 s",
            std::sync::mpsc::RecvTimeoutError::Disconnected => "panics",
        })
}

/// Compares the answers of a golden with those of `solve(name, inputs)`: 0 ulps. Figures on which OCCT breaks its
/// memory have to give any answer (outside_the_arrays.rs looks at some); numbers it never wrote are not compared.
pub fn compare(golden: &str, solve: Solve) {
    let (mut cases, mut numbers, mut crashes) = (0, 0, 0);
    let mut bad: Vec<String> = Vec::new();
    // OCCT reads outside an array on these: DEPARTURES.md, Adaptor2d_OffsetCurve.
    let known = |c: &&Value| c.get("fault").and_then(Value::as_str) != Some("range");
    for (n, case) in occt_testkit::golden(golden).iter().filter(known).enumerate() {
        let name = case["f"].as_str().unwrap();
        let r = match limited(solve, name, &case["a"]) {
            Ok(r) => r,
            Err(e) => {
                bad.push(format!("{n} {name}: {e}, OCCT {}", case["e"]));
                continue;
            }
        };
        cases += 1;
        if let Some(e) = case["e"].as_str() {
            if e == "crash" || e == "uninitialised" {
                crashes += 1;
            } else if r.as_ref().err().map(exception) != Some(e) {
                bad.push(format!("{n} {name}: {r:?}, OCCT throws {e}"));
            }
            continue;
        }
        let want: Vec<f64> = case["r"]
            .as_array()
            .unwrap()
            .iter()
            .map(|x| if x == "u" { UNWRITTEN } else { occt_testkit::f(x) })
            .collect();
        match r {
            Ok(got) if got.len() == want.len() => {
                let diff = |i: usize| want[i] != UNWRITTEN && occt_testkit::ulps(got[i], want[i]) != 0;
                numbers += got.len();
                if let Some(i) = (0..got.len()).find(|&i| diff(i)) {
                    let many = (0..got.len()).filter(|&i| diff(i)).count();
                    bad.push(format!(
                        "{n} {name}: {many} of {}, [{i}] is {:e}, OCCT {:e}",
                        got.len(),
                        got[i],
                        want[i]
                    ));
                }
            }
            Ok(got) => bad.push(format!(
                "{n} {name}: {} numbers, OCCT {}: {got:?} {want:?}",
                got.len(),
                want.len()
            )),
            Err(e) => bad.push(format!("{n} {name}: {e}, OCCT {want:?}")),
        }
    }
    eprintln!(
        "{golden}: {cases} cases, {numbers} numbers, {} differ, {crashes} without an answer of OCCT",
        bad.len()
    );
    let mut kinds = std::collections::BTreeMap::new();
    for b in &bad {
        *kinds.entry(b.split(' ').nth(1).unwrap().to_string()).or_insert(0) += 1;
    }
    assert!(
        bad.is_empty(),
        "{kinds:?}\n{}",
        bad.iter()
            .take(25)
            .map(|s| s.chars().take(600).collect())
            .collect::<Vec<String>>()
            .join("\n")
    );
}
