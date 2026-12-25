// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! The curve interface GCPnts and CPnts are templated on (Adaptor3d_Curve and Adaptor2d_Curve2d, resolved by
//! GCPnts_TCurveTypes.hxx). One trait serves both: OCCT itself lifts 2D points and vectors to `gp_Pnt(x, y, 0)` /
//! `gp_Vec(x, y, 0)` in every GCPnts routine that does geometry (TangentialDeflection, UniformDeflection,
//! QuasiUniformDeflection, CPnts_UniformDeflection), and where it keeps the 2D type (lengths of 2D vectors and
//! distances between 2D points) the 3D computation with z = 0 gives the same bits: `x*x + y*y + 0*0` equals
//! `x*x + y*y` and the square root is the same.
//!
//! Evaluation can raise (offset curves: Geom_UndefinedDerivative), so everything returns `Result`.

use occt_geom::{CurveType, Geom2dAdaptorCurve, GeomAdaptorCurve, GeomCurve, Shape};
use occt_gp::{Pnt, Vec3, XYZ};

use crate::curve_tool::CurveTool;
use crate::{Error, Result};

/// What GCPnts reads from a curve's Handle(Geom_BezierCurve) / Handle(Geom_BSplineCurve).
#[derive(Clone, Copy, Debug)]
pub struct PolyFacts {
    pub nb_poles: i32,
    pub degree: i32,
    pub rational: bool,
    /// The Geom curve's own FirstParameter (B-spline: first knot; Bezier: 0).
    pub first_parameter: f64,
}

/// Adaptor3d_Curve / Adaptor2d_Curve2d as GCPnts sees them (2D lifted to z = 0).
pub trait GcCurve {
    /// true for Adaptor3d_Curve, false for Adaptor2d_Curve2d (CPnts picks f3d/f2d by it; results are the same).
    const IS_3D: bool;
    fn first_parameter(&self) -> f64;
    fn last_parameter(&self) -> f64;
    fn get_type(&self) -> CurveType;
    fn nb_intervals(&self, s: Shape) -> Result<i32>;
    /// The `nb_intervals(s) + 1` bounds.
    fn intervals(&self, s: Shape) -> Result<Vec<f64>>;
    fn resolution(&self, r: f64) -> Result<f64>;
    fn is_periodic(&self) -> Result<bool>;
    /// The adaptor's IsRational.
    fn is_rational(&self) -> Result<bool>;
    /// The adaptor's Degree.
    fn degree(&self) -> Result<i32>;
    /// The adaptor's NbPoles.
    fn nb_poles(&self) -> Result<i32>;
    fn circle_radius(&self) -> Result<f64>;
    fn d0(&self, u: f64) -> Result<Pnt>;
    fn d1(&self, u: f64) -> Result<(Pnt, Vec3)>;
    fn d2(&self, u: f64) -> Result<(Pnt, Vec3, Vec3)>;
    /// The adaptor's DN.
    fn dn(&self, u: f64, n: i32) -> Result<Vec3>;
    /// Handle(Geom_BezierCurve) of the adaptor.
    fn bezier_facts(&self) -> Result<PolyFacts>;
    /// Handle(Geom_BSplineCurve) of the adaptor.
    fn bspline_facts(&self) -> Result<PolyFacts>;
    /// `Bezier()->DN(u, n)` on the Geom curve.
    fn bezier_dn(&self, u: f64, n: i32) -> Result<Vec3>;
    /// `BSpline()->DN(u, n)` on the Geom curve.
    fn bspline_dn(&self, u: f64, n: i32) -> Result<Vec3>;
}

/// What the macros `gc_curve_3d` and `gc_curve_2d` need where they are used.
#[doc(hidden)]
pub mod prelude {
    pub use super::{p2, v2, GcCurve, PolyFacts, ToRes};
    pub use crate::error::Result;
    pub use occt_geom::geom2d::GeomCurve2d;
    pub use occt_geom::{CurveType, GeomCurve, Shape};
    pub use occt_gp::{Pnt, Vec3};
    pub use std::borrow::Borrow;
}

#[doc(hidden)]
#[inline]
pub fn p2(p: occt_gp::Pnt2d) -> Pnt {
    Pnt(XYZ::new(p.x(), p.y(), 0.0))
}
#[doc(hidden)]
#[inline]
pub fn v2(v: occt_gp::Vec2d) -> Vec3 {
    Vec3(XYZ::new(v.x(), v.y(), 0.0))
}

/// GcCurve for an adaptor of a 3D curve, from its own functions of the same names.
#[macro_export]
macro_rules! gc_curve_3d {
    ($t:ty, $res:expr) => {
        const _: () = {
        use $crate::gcpnts::curve::prelude::*;
        impl GcCurve for $t {
            const IS_3D: bool = true;
            #[inline]
            fn first_parameter(&self) -> f64 {
                <$t>::first_parameter(self)
            }
            #[inline]
            fn last_parameter(&self) -> f64 {
                <$t>::last_parameter(self)
            }
            #[inline]
            fn get_type(&self) -> CurveType {
                <$t>::get_type(self)
            }
            fn nb_intervals(&self, s: Shape) -> Result<i32> {
                Ok(<$t>::nb_intervals(self, s)?)
            }
            fn intervals(&self, s: Shape) -> Result<Vec<f64>> {
                Ok(<$t>::intervals(self, s)?)
            }
            fn resolution(&self, r: f64) -> Result<f64> {
                let f: fn(&$t, f64) -> Result<f64> = $res;
                f(self, r)
            }
            fn is_periodic(&self) -> Result<bool> {
                Ok(<$t>::is_periodic(self)?)
            }
            fn is_rational(&self) -> Result<bool> {
                #[allow(clippy::useless_conversion, clippy::needless_question_mark)]
                Ok(<$t>::is_rational(self).to_res()?)
            }
            fn degree(&self) -> Result<i32> {
                Ok(<$t>::degree(self)?)
            }
            fn nb_poles(&self) -> Result<i32> {
                Ok(<$t>::nb_poles(self)?)
            }
            fn circle_radius(&self) -> Result<f64> {
                Ok(<$t>::circle(self)?.radius())
            }
            #[inline]
            fn d0(&self, u: f64) -> Result<Pnt> {
                Ok(<$t>::d0(self, u)?)
            }
            #[inline]
            fn d1(&self, u: f64) -> Result<(Pnt, Vec3)> {
                let r = <$t>::d1(self, u)?;
                Ok((r.p, r.d1))
            }
            #[inline]
            fn d2(&self, u: f64) -> Result<(Pnt, Vec3, Vec3)> {
                let r = <$t>::d2(self, u)?;
                Ok((r.p, r.d1, r.d2))
            }
            fn dn(&self, u: f64, n: i32) -> Result<Vec3> {
                Ok(<$t>::dn(self, u, n)?)
            }
            fn bezier_facts(&self) -> Result<PolyFacts> {
                let b = <$t>::bezier(self)?;
                let b: &occt_geom::BezierCurve = b.borrow();
                Ok(PolyFacts {
                    nb_poles: b.nb_poles(),
                    degree: b.degree(),
                    rational: b.is_rational(),
                    first_parameter: GeomCurve::first_parameter(b),
                })
            }
            fn bspline_facts(&self) -> Result<PolyFacts> {
                let b = <$t>::bspline(self)?;
                let b: &occt_geom::BSplineCurve = b.borrow();
                Ok(PolyFacts {
                    nb_poles: b.nb_poles(),
                    degree: b.degree(),
                    rational: b.is_rational(),
                    first_parameter: GeomCurve::first_parameter(b),
                })
            }
            fn bezier_dn(&self, u: f64, n: i32) -> Result<Vec3> {
                let b = <$t>::bezier(self)?;
                let b: &occt_geom::BezierCurve = b.borrow();
                Ok(GeomCurve::dn(b, u, n)?)
            }
            fn bspline_dn(&self, u: f64, n: i32) -> Result<Vec3> {
                let b = <$t>::bspline(self)?;
                let b: &occt_geom::BSplineCurve = b.borrow();
                Ok(GeomCurve::dn(b, u, n)?)
            }
        }
        };
    };
}

/// Lets `is_rational` returning `bool` or `Result<bool>` share one macro.
#[doc(hidden)]
pub trait ToRes<T> {
    fn to_res(self) -> Result<T>;
}
impl ToRes<bool> for bool {
    fn to_res(self) -> Result<bool> {
        Ok(self)
    }
}
impl<E: Into<Error>> ToRes<bool> for std::result::Result<bool, E> {
    fn to_res(self) -> Result<bool> {
        self.map_err(Into::into)
    }
}

gc_curve_3d!(GeomAdaptorCurve, |c, r| Ok(GeomAdaptorCurve::resolution(c, r)));

/// GcCurve for an adaptor of a 2D curve.
#[macro_export]
macro_rules! gc_curve_2d {
    ($t:ty, $bz:expr, $bs:expr) => {
        const _: () = {
        use $crate::gcpnts::curve::prelude::*;
        impl GcCurve for $t {
            const IS_3D: bool = false;
            #[inline]
            fn first_parameter(&self) -> f64 {
                <$t>::first_parameter(self)
            }
            #[inline]
            fn last_parameter(&self) -> f64 {
                <$t>::last_parameter(self)
            }
            #[inline]
            fn get_type(&self) -> CurveType {
                <$t>::get_type(self)
            }
            fn nb_intervals(&self, s: Shape) -> Result<i32> {
                Ok(<$t>::nb_intervals(self, s)?)
            }
            fn intervals(&self, s: Shape) -> Result<Vec<f64>> {
                Ok(<$t>::intervals(self, s)?)
            }
            fn resolution(&self, r: f64) -> Result<f64> {
                Ok(<$t>::resolution(self, r))
            }
            fn is_periodic(&self) -> Result<bool> {
                Ok(<$t>::is_periodic(self)?)
            }
            fn is_rational(&self) -> Result<bool> {
                #[allow(clippy::useless_conversion, clippy::needless_question_mark)]
                Ok(<$t>::is_rational(self).to_res()?)
            }
            fn degree(&self) -> Result<i32> {
                Ok(<$t>::degree(self)?)
            }
            fn nb_poles(&self) -> Result<i32> {
                Ok(<$t>::nb_poles(self)?)
            }
            fn circle_radius(&self) -> Result<f64> {
                Ok(<$t>::circle(self)?.radius())
            }
            #[inline]
            fn d0(&self, u: f64) -> Result<Pnt> {
                Ok(p2(<$t>::d0(self, u)?))
            }
            #[inline]
            fn d1(&self, u: f64) -> Result<(Pnt, Vec3)> {
                let r = <$t>::d1(self, u)?;
                Ok((p2(r.p), v2(r.d1)))
            }
            #[inline]
            fn d2(&self, u: f64) -> Result<(Pnt, Vec3, Vec3)> {
                let r = <$t>::d2(self, u)?;
                Ok((p2(r.p), v2(r.d1), v2(r.d2)))
            }
            fn dn(&self, u: f64, n: i32) -> Result<Vec3> {
                Ok(v2(<$t>::dn(self, u, n)?))
            }
            fn bezier_facts(&self) -> Result<PolyFacts> {
                let b = $bz(self)?;
                Ok(PolyFacts {
                    nb_poles: b.nb_poles(),
                    degree: b.degree(),
                    rational: b.is_rational(),
                    first_parameter: GeomCurve2d::first_parameter(b),
                })
            }
            fn bspline_facts(&self) -> Result<PolyFacts> {
                let b = $bs(self)?;
                Ok(PolyFacts {
                    nb_poles: b.nb_poles(),
                    degree: b.degree(),
                    rational: b.is_rational(),
                    first_parameter: GeomCurve2d::first_parameter(b),
                })
            }
            fn bezier_dn(&self, u: f64, n: i32) -> Result<Vec3> {
                Ok(v2(GeomCurve2d::dn($bz(self)?, u, n)?))
            }
            fn bspline_dn(&self, u: f64, n: i32) -> Result<Vec3> {
                Ok(v2(GeomCurve2d::dn($bs(self)?, u, n)?))
            }
        }
        };
    };
}

fn g2_bz(c: &Geom2dAdaptorCurve) -> Result<&occt_geom::geom2d::BezierCurve2d> {
    c.bezier().ok_or(Error::NoSuchObject("Geom2dAdaptor_Curve::Bezier"))
}
fn g2_bs(c: &Geom2dAdaptorCurve) -> Result<&occt_geom::geom2d::BSplineCurve2d> {
    c.bspline().ok_or(Error::NoSuchObject("Geom2dAdaptor_Curve::BSpline"))
}
gc_curve_2d!(Geom2dAdaptorCurve, g2_bz, g2_bs);

/// An Extrema_CurveTool as a GCPnts curve: both are the same Adaptor3d_Curve in OCCT.
pub struct ToolCurve<'a, C: CurveTool + ?Sized>(pub &'a C);

fn facts_bz(b: &occt_geom::BezierCurve) -> PolyFacts {
    PolyFacts { nb_poles: b.nb_poles(), degree: b.degree(), rational: b.is_rational(), first_parameter: GeomCurve::first_parameter(b) }
}
fn facts_bs(b: &occt_geom::BSplineCurve) -> PolyFacts {
    PolyFacts { nb_poles: b.nb_poles(), degree: b.degree(), rational: b.is_rational(), first_parameter: GeomCurve::first_parameter(b) }
}

impl<C: CurveTool + ?Sized> GcCurve for ToolCurve<'_, C> {
    const IS_3D: bool = true;
    fn first_parameter(&self) -> f64 {
        self.0.first_parameter()
    }
    fn last_parameter(&self) -> f64 {
        self.0.last_parameter()
    }
    fn get_type(&self) -> CurveType {
        self.0.get_type()
    }
    fn nb_intervals(&self, s: Shape) -> Result<i32> {
        Ok(self.0.nb_intervals(s)?)
    }
    fn intervals(&self, s: Shape) -> Result<Vec<f64>> {
        Ok(self.0.intervals(s)?)
    }
    fn resolution(&self, r: f64) -> Result<f64> {
        Ok(self.0.resolution(r))
    }
    fn is_periodic(&self) -> Result<bool> {
        Ok(self.0.is_periodic()?)
    }
    /// Adaptor3d_Curve::IsRational/Degree/NbPoles of a Bezier or B-spline (Standard_NoSuchObject otherwise).
    fn is_rational(&self) -> Result<bool> {
        Ok(self.poly()?.rational)
    }
    fn degree(&self) -> Result<i32> {
        Ok(self.poly()?.degree)
    }
    fn nb_poles(&self) -> Result<i32> {
        Ok(self.poly()?.nb_poles)
    }
    fn circle_radius(&self) -> Result<f64> {
        Ok(self.0.circle()?.radius())
    }
    fn d0(&self, u: f64) -> Result<Pnt> {
        Ok(self.0.value(u)?)
    }
    fn d1(&self, u: f64) -> Result<(Pnt, Vec3)> {
        Ok(self.0.d1(u)?)
    }
    fn d2(&self, u: f64) -> Result<(Pnt, Vec3, Vec3)> {
        Ok(self.0.d2(u)?)
    }
    fn dn(&self, u: f64, n: i32) -> Result<Vec3> {
        Ok(self.0.dn(u, n)?)
    }
    fn bezier_facts(&self) -> Result<PolyFacts> {
        Ok(facts_bz(self.0.bezier()?))
    }
    fn bspline_facts(&self) -> Result<PolyFacts> {
        Ok(facts_bs(self.0.bspline()?))
    }
    fn bezier_dn(&self, u: f64, n: i32) -> Result<Vec3> {
        Ok(GeomCurve::dn(self.0.bezier()?, u, n)?)
    }
    fn bspline_dn(&self, u: f64, n: i32) -> Result<Vec3> {
        Ok(GeomCurve::dn(self.0.bspline()?, u, n)?)
    }
}

impl<C: CurveTool + ?Sized> ToolCurve<'_, C> {
    fn poly(&self) -> Result<PolyFacts> {
        match self.0.get_type() {
            CurveType::BezierCurve => self.bezier_facts(),
            CurveType::BSplineCurve => self.bspline_facts(),
            _ => Err(Error::NoSuchObject("Adaptor3d_Curve: not a Bezier or B-spline curve")),
        }
    }
}
