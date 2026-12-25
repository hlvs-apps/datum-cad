// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! TKTopAlgo/Bisector: the curves of the points that are as far from one curve (or point) as from another.
//! [`BisecAna`] holds a line or a conic, [`BisecCC`] and [`BisecPC`] compute their points, [`Bisec`] picks the kind.

pub mod ana;
pub mod bisec;
pub mod cc;
pub mod inter;
pub mod pc;

use occt_geom::geom2d::{Curve2d, GeomCurve2d, HCurve2d, OtherCurve2d, TrimmedCurve2d};
use occt_geom::Shape;
use occt_gp::{gp, precision, Pnt2d, Trsf2d, Vec2d};
use occt_math::{Function, FunctionWithDerivative};

use crate::{Error, Result};

pub use ana::BisecAna;
pub use bisec::Bisec;
pub use cc::BisecCC;
pub use inter::Inter;
pub use pc::BisecPC;

/// GeomAbs_JoinType: how the parallels of two edges meet at a salient vertex.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum JoinType {
    Arc,
    Tangent,
    Intersection,
}

/// By which rules the map of bisectors is made.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum Rules {
    /// With the repairs that DEPARTURES.md names.
    #[default]
    Repaired,
    /// As OCCT does it, to the last bit.
    Occt,
}

/// Bisector::IsConvex
pub fn is_convex(cu: &Curve2d, sign: f64) -> Result<bool> {
    let u1 = (cu.last_parameter() + cu.first_parameter()) / 2.;
    let d = cu.d2(u1)?;
    Ok(sign * d.d1.crossed(&d.d2) < 1.0e-5)
}

/// Bisector_Curve, as seen from a Geom2d curve.
#[derive(Clone, Copy, Debug)]
pub enum BisectorCurve<'a> {
    Ana(&'a BisecAna),
    CC(&'a BisecCC),
    PC(&'a BisecPC),
}

impl<'a> BisectorCurve<'a> {
    /// `down_cast<Bisector_Curve>`
    pub fn of(c: &'a Curve2d) -> Option<BisectorCurve<'a>> {
        let Curve2d::Other(o) = c else { return None };
        if let Some(b) = o.downcast::<BisecAna>() {
            Some(BisectorCurve::Ana(b))
        } else if let Some(b) = o.downcast::<BisecCC>() {
            Some(BisectorCurve::CC(b))
        } else {
            o.downcast::<BisecPC>().map(BisectorCurve::PC)
        }
    }
    /// The bisector under a trimmed bisector.
    pub fn of_trimmed(t: &'a TrimmedCurve2d) -> Result<BisectorCurve<'a>> {
        BisectorCurve::of(t.basis_curve()).ok_or(Error::NoSuchObject("Bisector_Curve"))
    }
    pub fn parameter(&self, p: &Pnt2d) -> Result<f64> {
        match self {
            BisectorCurve::Ana(b) => b.parameter(p),
            BisectorCurve::CC(b) => b.parameter(p),
            BisectorCurve::PC(b) => b.parameter(p),
        }
    }
    pub fn is_extend_at_start(&self) -> bool {
        match self {
            BisectorCurve::Ana(_) => false,
            BisectorCurve::CC(b) => b.is_extend_at_start(),
            BisectorCurve::PC(b) => b.is_extend_at_start(),
        }
    }
    pub fn is_extend_at_end(&self) -> bool {
        match self {
            BisectorCurve::Ana(_) => false,
            BisectorCurve::CC(b) => b.is_extend_at_end(),
            BisectorCurve::PC(b) => b.is_extend_at_end(),
        }
    }
    /// The intervals of continuity.
    pub fn intervals(&self) -> Vec<(f64, f64)> {
        match self {
            BisectorCurve::Ana(b) => vec![(b.first_parameter(), b.last_parameter())],
            BisectorCurve::CC(b) => b.intervals(),
            BisectorCurve::PC(b) => b.intervals(),
        }
    }
}

/// `new Geom2d_TrimmedCurve(Bis, UFirst, ULast)`: the constructor copies the bisector.
pub(crate) fn trimmed(bis: OtherCurve2d, u_first: f64, u_last: f64) -> Result<TrimmedCurve2d> {
    Ok(TrimmedCurve2d::with_defaults(Curve2d::Other(bis.clone()), u_first, u_last)?)
}

/// A curve one class of continuity below another, as the bisectors report it.
fn one_less(c: Shape) -> Shape {
    match c {
        Shape::C2 => Shape::C1,
        Shape::C3 => Shape::C2,
        Shape::CN => Shape::CN,
        _ => Shape::C0,
    }
}

/// The signed curvature, 0 where the first derivative vanishes (Curvature of Bisector_BisecCC.cxx).
fn curvature(c: &Curve2d, u: f64, tol: f64) -> Result<f64> {
    let d = c.d2(u)?;
    let norm2 = d.d1.square_magnitude();
    Ok(if norm2 < tol { 0.0 } else { d.d1.crossed(&d.d2) / (norm2 * norm2.sqrt()) })
}

/// Bisector_PointOnBis
#[derive(Clone, Copy, Debug, Default)]
pub struct PointOnBis {
    pub param_on_c1: f64,
    pub param_on_c2: f64,
    pub param_on_bis: f64,
    pub distance: f64,
    pub point: Pnt2d,
}

/// Bisector_PolyBis: points of a bisector in the order of their parameters. OCCT's array holds default points where
/// none was put, and they are read.
#[derive(Clone, Debug, Default)]
pub struct PolyBis {
    points: Vec<PointOnBis>,
}

impl PolyBis {
    pub fn append(&mut self, p: PointOnBis) {
        self.points.push(p);
    }
    pub fn length(&self) -> i32 {
        self.points.len() as i32
    }
    pub fn is_empty(&self) -> bool {
        self.points.is_empty()
    }
    pub fn value(&self, index: i32) -> PointOnBis {
        usize::try_from(index - 1).ok().and_then(|i| self.points.get(i)).copied().unwrap_or_default()
    }
    pub fn first(&self) -> PointOnBis {
        self.value(1)
    }
    pub fn last(&self) -> PointOnBis {
        self.value(self.length())
    }
    pub fn points(&self) -> &[PointOnBis] {
        &self.points
    }

    /// Interval(U): the index of the piece the parameter lies in.
    pub fn interval(&self, u: f64) -> i32 {
        let nb = self.length();
        if self.last().param_on_bis - u < gp::resolution() {
            return nb - 1;
        }
        let du = (self.last().param_on_bis - self.first().param_on_bis) / (nb - 1) as f64;
        if du <= gp::resolution() {
            return 1;
        }
        let mut int_u = ((u - self.first().param_on_bis).abs() / du) as i32;
        int_u += 1;
        if self.value(int_u).param_on_bis >= u {
            for i in (1..=int_u).rev() {
                if self.value(i).param_on_bis <= u {
                    int_u = i;
                    break;
                }
            }
        } else {
            for i in int_u..nb {
                if self.value(i).param_on_bis >= u {
                    int_u = i - 1;
                    break;
                }
            }
        }
        int_u
    }

    pub fn transform(&mut self, t: &Trsf2d) {
        for p in &mut self.points {
            p.point.transform(t);
        }
    }
}

/// Bisector_FunctionH: `F = P1P2.(||T2|| T1 + T2)`.
pub(crate) struct FunctionH<'a> {
    curve2: &'a HCurve2d,
    p1: Pnt2d,
    t1: Vec2d,
    /// An exception of the curve, which OCCT throws through the root finder.
    error: Option<Error>,
}

impl<'a> FunctionH<'a> {
    pub(crate) fn new(curve2: &'a HCurve2d, p1: Pnt2d, mut t1: Vec2d) -> Result<Self> {
        t1.normalize()?;
        Ok(FunctionH { curve2, p1, t1, error: None })
    }
    pub(crate) fn check(&mut self) -> Result<()> {
        self.error.take().map_or(Ok(()), Err)
    }
}

impl Function for FunctionH<'_> {
    fn value(&mut self, x: f64, f: &mut f64) -> bool {
        let d = match self.curve2.d1(x) {
            Ok(d) => d,
            Err(e) => {
                self.error.get_or_insert(e.into());
                return false;
            }
        };
        let (p2, t2) = (d.p, d.d1);
        let norm_t2 = t2.magnitude();
        let ax = norm_t2 * self.t1.x() - t2.x();
        let ay = norm_t2 * self.t1.y() - t2.y();
        *f = (self.p1.x() - p2.x()) * ax + (self.p1.y() - p2.y()) * ay;
        true
    }
}

impl FunctionWithDerivative for FunctionH<'_> {
    fn derivative(&mut self, x: f64, d: &mut f64) -> bool {
        let mut f = 0.0;
        self.values(x, &mut f, d)
    }
    fn values(&mut self, x: f64, f: &mut f64, d: &mut f64) -> bool {
        let c = match self.curve2.d2(x) {
            Ok(c) => c,
            Err(e) => {
                self.error.get_or_insert(e.into());
                return false;
            }
        };
        let (p2, t2, t2v) = (c.p, c.d1, c.d2);
        let norm_t2 = t2.magnitude();
        let ax = norm_t2 * self.t1.x() - t2.x();
        let ay = norm_t2 * self.t1.y() - t2.y();
        *f = (self.p1.x() - p2.x()) * ax + (self.p1.y() - p2.y()) * ay;
        let scal = t2.dot(&t2v) / norm_t2;
        let dax = scal * self.t1.x() - t2v.x();
        let day = scal * self.t1.y() - t2v.y();
        *d = -t2.x() * ax - t2.y() * ay + (self.p1.x() - p2.x()) * dax + (self.p1.y() - p2.y()) * day;
        true
    }
}

/// Bisector_FunctionInter: the difference of the distances from a curve to two bisectors with its parameter.
pub(crate) struct FunctionInter<'a> {
    pub(crate) curve: &'a HCurve2d,
    pub(crate) bisector1: &'a BisecCC,
    pub(crate) bisector2: &'a BisecCC,
    pub(crate) error: Option<Error>,
}

impl FunctionInter<'_> {
    fn eval(&self, x: f64) -> Result<f64> {
        let pc = self.curve.d0(x)?;
        let pb1 = self.bisector1.d0(x)?;
        let pb2 = self.bisector2.d0(x)?;
        Ok(pc.distance(&pb1) - pc.distance(&pb2))
    }
    fn eval_values(&self, x: f64) -> Result<(f64, f64)> {
        let c = self.curve.d1(x)?;
        let b1 = self.bisector1.d1(x)?;
        let b2 = self.bisector2.d1(x)?;
        let f1 = c.p.distance(&b1.p);
        let f2 = c.p.distance(&b2.p);
        let df = |f: f64, b: &occt_geom::Curve2dD1| {
            if f.abs() < gp::resolution() {
                precision::infinite()
            } else {
                ((c.p.x() - b.p.x()) * (c.d1.x() - b.d1.x()) + (c.p.y() - b.p.y()) * (c.d1.y() - b.d1.y())) / f
            }
        };
        Ok((f1 - f2, df(f1, &b1) - df(f2, &b2)))
    }
}

impl Function for FunctionInter<'_> {
    fn value(&mut self, x: f64, f: &mut f64) -> bool {
        match self.eval(x) {
            Ok(v) => {
                *f = v;
                true
            }
            Err(e) => {
                self.error.get_or_insert(e);
                false
            }
        }
    }
}

impl FunctionWithDerivative for FunctionInter<'_> {
    fn derivative(&mut self, x: f64, d: &mut f64) -> bool {
        let mut f = 0.0;
        self.values(x, &mut f, d)
    }
    fn values(&mut self, x: f64, f: &mut f64, d: &mut f64) -> bool {
        match self.eval_values(x) {
            Ok((v, dv)) => {
                *f = v;
                *d = dv;
                true
            }
            Err(e) => {
                self.error.get_or_insert(e);
                false
            }
        }
    }
}
