// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! The Geom2d_Curve classes that live above TKG2d (Bisector_Curve and its kinds in TKTopAlgo/Bisector).
//! [`crate::Geom2dAdaptorCurve`] gives such a curve the type GeomAbs_OtherCurve and evaluates the curve itself.

use std::any::Any;
use std::fmt::Debug;

use occt_gp::{Pnt2d, Trsf2d, Vec2d};

use crate::geom2d::GeomCurve2d;
use crate::{Curve2dD1, Curve2dD2, Curve2dD3, Result, Shape};

/// What a Geom2d_Curve class of a higher package has to offer.
pub trait OtherGeomCurve2d: GeomCurve2d + Debug + Send + Sync {
    /// Geom2d_Geometry::Copy.
    fn copy(&self) -> Box<dyn OtherGeomCurve2d>;
    fn as_any(&self) -> &dyn Any;
    fn as_any_mut(&mut self) -> &mut dyn Any;
    /// The name of the C++ class.
    fn type_name(&self) -> &'static str;
    /// False when Reverse() throws Standard_NotImplemented. Geom2d_TrimmedCurve::SetTrim asks first; a call of
    /// [`GeomCurve2d::reverse`] on such a curve does nothing.
    fn can_reverse(&self) -> bool;
}

/// `Handle(Geom2d_Curve)` on a class of a higher package. Cloning is Copy().
#[derive(Debug)]
pub struct OtherCurve2d(Box<dyn OtherGeomCurve2d>);

impl OtherCurve2d {
    pub fn new(c: impl OtherGeomCurve2d + 'static) -> OtherCurve2d {
        OtherCurve2d(Box::new(c))
    }
    /// `down_cast<T>`.
    pub fn downcast<T: 'static>(&self) -> Option<&T> {
        self.0.as_any().downcast_ref()
    }
    /// `down_cast<T>`, to change the curve.
    pub fn downcast_mut<T: 'static>(&mut self) -> Option<&mut T> {
        self.0.as_any_mut().downcast_mut()
    }
    pub fn type_name(&self) -> &'static str {
        self.0.type_name()
    }
    pub fn can_reverse(&self) -> bool {
        self.0.can_reverse()
    }
}

impl Clone for OtherCurve2d {
    fn clone(&self) -> Self {
        OtherCurve2d(self.0.copy())
    }
}

impl GeomCurve2d for OtherCurve2d {
    fn d0(&self, u: f64) -> Result<Pnt2d> {
        self.0.d0(u)
    }
    fn d1(&self, u: f64) -> Result<Curve2dD1> {
        self.0.d1(u)
    }
    fn d2(&self, u: f64) -> Result<Curve2dD2> {
        self.0.d2(u)
    }
    fn d3(&self, u: f64) -> Result<Curve2dD3> {
        self.0.d3(u)
    }
    fn dn(&self, u: f64, n: i32) -> Result<Vec2d> {
        self.0.dn(u, n)
    }
    fn first_parameter(&self) -> f64 {
        self.0.first_parameter()
    }
    fn last_parameter(&self) -> f64 {
        self.0.last_parameter()
    }
    fn is_closed(&self) -> bool {
        self.0.is_closed()
    }
    fn is_periodic(&self) -> bool {
        self.0.is_periodic()
    }
    fn period(&self) -> Result<f64> {
        self.0.period()
    }
    fn continuity(&self) -> Shape {
        self.0.continuity()
    }
    fn is_cn(&self, n: i32) -> Result<bool> {
        self.0.is_cn(n)
    }
    fn reversed_parameter(&self, u: f64) -> f64 {
        self.0.reversed_parameter(u)
    }
    fn transformed_parameter(&self, u: f64, t: &Trsf2d) -> f64 {
        self.0.transformed_parameter(u, t)
    }
    fn parametric_transformation(&self, t: &Trsf2d) -> f64 {
        self.0.parametric_transformation(t)
    }
    fn reverse(&mut self) {
        self.0.reverse()
    }
    fn transform(&mut self, t: &Trsf2d) -> Result<()> {
        self.0.transform(t)
    }
}
