// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! Adaptor2d_Curve2d (ModelingData/TKG2d/Adaptor2d/Adaptor2d_Curve2d.hxx) as a trait, and Adaptor2d_OffsetCurve
//! (Adaptor2d_OffsetCurve.hxx/.cxx): a curve at a signed distance from another one, computed from that curve's
//! derivatives. A positive offset lies on the right of the direction of travel.
//!
//! OCCT's accessors that the offset curve cannot answer throw Standard_NoSuchObject; here they are `Err`.

use occt_gp::{precision, Circ2d, Dir2d, Elips2d, Hypr2d, Lin2d, Parab2d, Pnt2d, Vec2d, XY};

use crate::adaptor::CurveType;
use crate::adaptor2d::Geom2dAdaptorCurve;
use crate::geom2d::offset::{calc_d0, calc_d1, calc_d2, calc_d3};
use crate::geom2d::{BSplineCurve2d, BezierCurve2d};
use crate::{Curve2dD1, Curve2dD2, Curve2dD3, Error, Result, Shape};

/// Adaptor2d_Curve2d: what the algorithms on plane curves ask of a curve.
pub trait Adaptor2dCurve {
    fn first_parameter(&self) -> f64;
    fn last_parameter(&self) -> f64;
    fn continuity(&self) -> Result<Shape>;
    fn nb_intervals(&self, s: Shape) -> Result<i32>;
    /// The `nb_intervals(s) + 1` bounds.
    fn intervals(&self, s: Shape) -> Result<Vec<f64>>;
    fn is_closed(&self) -> Result<bool>;
    fn is_periodic(&self) -> Result<bool>;
    fn period(&self) -> Result<f64>;
    fn value(&self, u: f64) -> Result<Pnt2d>;
    fn d1(&self, u: f64) -> Result<Curve2dD1>;
    fn d2(&self, u: f64) -> Result<Curve2dD2>;
    fn d3(&self, u: f64) -> Result<Curve2dD3>;
    fn dn(&self, u: f64, n: i32) -> Result<Vec2d>;
    fn resolution(&self, ruv: f64) -> f64;
    fn get_type(&self) -> CurveType;
    fn line(&self) -> Result<Lin2d>;
    fn circle(&self) -> Result<Circ2d>;
    fn ellipse(&self) -> Result<Elips2d>;
    fn hyperbola(&self) -> Result<Hypr2d>;
    fn parabola(&self) -> Result<Parab2d>;
    fn degree(&self) -> Result<i32>;
    fn is_rational(&self) -> bool;
    fn nb_poles(&self) -> Result<i32>;
    fn nb_knots(&self) -> Result<i32>;
    /// `None` is OCCT's null handle.
    fn bezier(&self) -> Option<&BezierCurve2d>;
    /// `None` is OCCT's null handle.
    fn bspline(&self) -> Option<&BSplineCurve2d>;
    fn nb_samples(&self) -> Result<i32>;
}

macro_rules! forward {
    ($($name:ident($($arg:ident: $ty:ty),*) -> $ret:ty;)*) => {
        $(#[inline]
        fn $name(&self $(, $arg: $ty)*) -> $ret {
            Geom2dAdaptorCurve::$name(self $(, $arg)*)
        })*
    };
}

impl Adaptor2dCurve for Geom2dAdaptorCurve {
    forward! {
        first_parameter() -> f64;
        last_parameter() -> f64;
        continuity() -> Result<Shape>;
        nb_intervals(s: Shape) -> Result<i32>;
        intervals(s: Shape) -> Result<Vec<f64>>;
        is_closed() -> Result<bool>;
        is_periodic() -> Result<bool>;
        period() -> Result<f64>;
        value(u: f64) -> Result<Pnt2d>;
        d1(u: f64) -> Result<Curve2dD1>;
        d2(u: f64) -> Result<Curve2dD2>;
        d3(u: f64) -> Result<Curve2dD3>;
        dn(u: f64, n: i32) -> Result<Vec2d>;
        resolution(ruv: f64) -> f64;
        get_type() -> CurveType;
        line() -> Result<Lin2d>;
        circle() -> Result<Circ2d>;
        ellipse() -> Result<Elips2d>;
        hyperbola() -> Result<Hypr2d>;
        parabola() -> Result<Parab2d>;
        degree() -> Result<i32>;
        is_rational() -> bool;
        nb_poles() -> Result<i32>;
        nb_knots() -> Result<i32>;
        bezier() -> Option<&BezierCurve2d>;
        bspline() -> Option<&BSplineCurve2d>;
        nb_samples() -> Result<i32>;
    }
}

/// Adaptor2d_OffsetCurve on a borrowed basis curve.
#[derive(Clone, Copy)]
pub struct OffsetAdaptorCurve2d<'a> {
    curve: &'a dyn Adaptor2dCurve,
    offset: f64,
    first: f64,
    last: f64,
}

const NO_OBJECT: Error = Error::NoSuchObject("Adaptor2d_OffsetCurve");

impl<'a> OffsetAdaptorCurve2d<'a> {
    /// Adaptor2d_OffsetCurve(C, Offset): on the whole range of `curve`.
    pub fn new(curve: &'a dyn Adaptor2dCurve, offset: f64) -> OffsetAdaptorCurve2d<'a> {
        OffsetAdaptorCurve2d {
            curve,
            offset,
            first: curve.first_parameter(),
            last: curve.last_parameter(),
        }
    }
    /// Adaptor2d_OffsetCurve(C, Offset, WFirst, WLast).
    pub fn with_bounds(curve: &'a dyn Adaptor2dCurve, offset: f64, first: f64, last: f64) -> OffsetAdaptorCurve2d<'a> {
        OffsetAdaptorCurve2d {
            curve,
            offset,
            first,
            last,
        }
    }
    /// Adaptor2d_OffsetCurve(C): the curve itself on the empty range [0, 0], until it is loaded.
    pub fn unloaded(curve: &'a dyn Adaptor2dCurve) -> OffsetAdaptorCurve2d<'a> {
        OffsetAdaptorCurve2d {
            curve,
            offset: 0.0,
            first: 0.0,
            last: 0.0,
        }
    }
    /// Load(Offset): another distance on the whole range of the basis curve.
    pub fn load(&mut self, offset: f64) {
        *self = OffsetAdaptorCurve2d::new(self.curve, offset);
    }
    /// Curve()
    pub fn curve(&self) -> &'a dyn Adaptor2dCurve {
        self.curve
    }
    /// Offset()
    pub fn offset(&self) -> f64 {
        self.offset
    }
    /// Trim(First, Last, Tol)
    pub fn trim(&self, first: f64, last: f64) -> OffsetAdaptorCurve2d<'a> {
        OffsetAdaptorCurve2d { first, last, ..*self }
    }

    /// The continuity asked of the basis curve for intervals of continuity `s`.
    fn basis_shape(s: Shape) -> Shape {
        match s {
            Shape::C0 => Shape::C1,
            Shape::G1 => Shape::G2,
            Shape::C1 => Shape::C2,
            Shape::G2 => Shape::C3,
            _ => Shape::CN,
        }
    }

    /// The bounds of the basis curve's intervals and the first and last one (0-based) inside this curve's range.
    /// `None`: one interval, also where OCCT looks for a bound outside its array because the range holds none.
    fn basis_intervals(&self, s: Shape) -> Result<Option<(Vec<f64>, usize, usize)>> {
        let sh = Self::basis_shape(s);
        if self.curve.nb_intervals(sh)? == 1 {
            return Ok(None);
        }
        let t = self.curve.intervals(sh)?;
        let first = t.iter().position(|&x| x > self.first);
        let last = t.iter().rposition(|&x| x < self.last);
        Ok(first.zip(last).map(|(first, last)| (t, first, last)))
    }
}

impl Adaptor2dCurve for OffsetAdaptorCurve2d<'_> {
    fn first_parameter(&self) -> f64 {
        self.first
    }
    fn last_parameter(&self) -> f64 {
        self.last
    }
    fn continuity(&self) -> Result<Shape> {
        Ok(match self.curve.continuity()? {
            Shape::CN => Shape::CN,
            Shape::C3 => Shape::C2,
            Shape::C2 => Shape::G2,
            Shape::G2 => Shape::C1,
            Shape::C1 => Shape::G1,
            Shape::G1 => Shape::C0,
            Shape::C0 => return Err(Error::Construction("Adaptor2d_OffsetCurve::IntervalContinuity")),
        })
    }
    fn nb_intervals(&self, s: Shape) -> Result<i32> {
        Ok(match self.basis_intervals(s)? {
            None => 1,
            Some((_, first, last)) => last as i32 + 2 - first as i32,
        })
    }
    fn intervals(&self, s: Shape) -> Result<Vec<f64>> {
        let Some((t, first, last)) = self.basis_intervals(s)? else {
            return Ok(vec![self.first, self.last]);
        };
        // OCCT reads past the basis curve's bounds when this range reaches beyond them.
        let mut ti = first
            .checked_sub(1)
            .and_then(|f| t.get(f..=last + 1))
            .ok_or(NO_OBJECT)?
            .to_vec();
        if let [begin, .., end] = ti.as_mut_slice() {
            *begin = self.first;
            *end = self.last;
        }
        Ok(ti)
    }
    fn is_closed(&self) -> Result<bool> {
        if self.offset == 0.0 {
            return self.curve.is_closed();
        }
        if self.curve.continuity()? == Shape::C0 || !self.curve.is_closed()? {
            return Ok(false);
        }
        let d0 = self.curve.d1(self.curve.first_parameter())?.d1;
        let d1 = self.curve.d1(self.curve.last_parameter())?.d1;
        Ok(d0.is_parallel(&d1, precision::angular())? && !d0.is_opposite(&d1, precision::angular())?)
    }
    fn is_periodic(&self) -> Result<bool> {
        self.curve.is_periodic()
    }
    fn period(&self) -> Result<f64> {
        self.curve.period()
    }
    /// Where the basis curve has no tangent, OCCT leaves the point of the basis curve; so do `d1` .. `d3`.
    fn value(&self, u: f64) -> Result<Pnt2d> {
        if self.offset == 0.0 {
            return self.curve.value(u);
        }
        let b = self.curve.d1(u)?;
        Ok(calc_d0(&b.p, &b.d1, self.offset).unwrap_or(b.p))
    }
    fn d1(&self, u: f64) -> Result<Curve2dD1> {
        if self.offset == 0.0 {
            return self.curve.d1(u);
        }
        let b = self.curve.d2(u)?;
        let (p, d1) = calc_d1(&b.p, &b.d1, &b.d2, self.offset).unwrap_or((b.p, b.d1));
        Ok(Curve2dD1 { p, d1 })
    }
    fn d2(&self, u: f64) -> Result<Curve2dD2> {
        if self.offset == 0.0 {
            return self.curve.d2(u);
        }
        let b = self.curve.d3(u)?;
        let (p, d1, d2) = calc_d2(&b.p, &b.d1, &b.d2, &b.d3, false, self.offset).unwrap_or((b.p, b.d1, b.d2));
        Ok(Curve2dD2 { p, d1, d2 })
    }
    fn d3(&self, u: f64) -> Result<Curve2dD3> {
        if self.offset == 0.0 {
            return self.curve.d3(u);
        }
        let d4 = self.curve.dn(u, 4)?;
        let b = self.curve.d3(u)?;
        let (p, d1, d2, d3) =
            calc_d3(&b.p, &b.d1, &b.d2, &b.d3, &d4, false, self.offset).unwrap_or((b.p, b.d1, b.d2, b.d3));
        Ok(Curve2dD3 { p, d1, d2, d3 })
    }
    /// OCCT throws Standard_NotImplemented here.
    fn dn(&self, _u: f64, _n: i32) -> Result<Vec2d> {
        Err(Error::NotImplemented("Adaptor2d_OffsetCurve::DN"))
    }
    fn resolution(&self, ruv: f64) -> f64 {
        precision::p_confusion_t(ruv)
    }
    fn get_type(&self) -> CurveType {
        let t = self.curve.get_type();
        if self.offset == 0.0 || t == CurveType::Line || t == CurveType::Circle {
            t
        } else {
            CurveType::OffsetCurve
        }
    }
    fn line(&self) -> Result<Lin2d> {
        if self.get_type() != CurveType::Line {
            return Err(NO_OBJECT);
        }
        let r = self.d1(0.0)?;
        Ok(Lin2d::new(r.p, Dir2d::from_vec(&r.d1)?))
    }
    fn circle(&self) -> Result<Circ2d> {
        if self.get_type() != CurveType::Circle {
            return Err(NO_OBJECT);
        }
        let c1 = self.curve.circle()?;
        if self.offset == 0.0 {
            return Ok(c1);
        }
        let mut axes = *c1.axis();
        let (xd, yd): (XY, XY) = (axes.x_direction().xy(), axes.y_direction().xy());
        let crossed = xd.x() * yd.y() - xd.y() * yd.x();
        let signe = if crossed > 0.0 { 1.0 } else { -1.0 };
        let mut radius = c1.radius();
        radius += signe * self.offset;
        if radius > 0.0 {
            Ok(Circ2d::from_parts_unchecked(axes, radius))
        } else if radius < 0.0 {
            radius = -radius;
            axes.set_x_direction(&axes.x_direction().reversed());
            Ok(Circ2d::from_parts_unchecked(axes, radius))
        } else {
            Err(NO_OBJECT)
        }
    }
    fn ellipse(&self) -> Result<Elips2d> {
        if self.offset == 0.0 {
            self.curve.ellipse()
        } else {
            Err(NO_OBJECT)
        }
    }
    fn hyperbola(&self) -> Result<Hypr2d> {
        if self.offset == 0.0 {
            self.curve.hyperbola()
        } else {
            Err(NO_OBJECT)
        }
    }
    fn parabola(&self) -> Result<Parab2d> {
        if self.offset == 0.0 {
            self.curve.parabola()
        } else {
            Err(NO_OBJECT)
        }
    }
    fn degree(&self) -> Result<i32> {
        if self.offset == 0.0 {
            self.curve.degree()
        } else {
            Err(NO_OBJECT)
        }
    }
    fn is_rational(&self) -> bool {
        self.offset == 0.0 && self.curve.is_rational()
    }
    fn nb_poles(&self) -> Result<i32> {
        if self.offset == 0.0 {
            self.curve.nb_poles()
        } else {
            Err(NO_OBJECT)
        }
    }
    fn nb_knots(&self) -> Result<i32> {
        if self.offset == 0.0 {
            self.curve.nb_knots()
        } else {
            Err(NO_OBJECT)
        }
    }
    fn bezier(&self) -> Option<&BezierCurve2d> {
        if self.offset == 0.0 {
            self.curve.bezier()
        } else {
            None
        }
    }
    fn bspline(&self) -> Option<&BSplineCurve2d> {
        if self.offset == 0.0 {
            self.curve.bspline()
        } else {
            None
        }
    }
    /// 20 to 300 points, by the poles or knots of the basis curve.
    fn nb_samples(&self) -> Result<i32> {
        let mut nbs = 20;
        match self.curve.get_type() {
            CurveType::BezierCurve => nbs = nbs.max(3 + self.curve.nb_poles()?),
            CurveType::BSplineCurve => nbs = nbs.max(self.curve.nb_knots()? * self.curve.degree()?),
            _ => {}
        }
        Ok(nbs.min(300))
    }
}
