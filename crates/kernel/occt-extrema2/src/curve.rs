// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! The Adaptor3d_Curve interface the curve/curve and curve/surface templates need beyond occt-extrema's
//! [`CurveTool`]: IsClosed, Degree, NbPoles, IsRational (GCPnts_AbscissaPoint::Length and Extrema_GGenExtCC call
//! them on the adaptor). [`Curve3`] extends [`CurveTool`]; it is implemented for `GeomAdaptorCurve` and for
//! [`AdCurve`], a CurveTool view of occt-brepadaptor's `CurveAdaptor` (BRepAdaptor_Curve, CompCurve, ...).

use occt_brepadaptor::{CurveAdaptor, CurveOnSurface};
use occt_extrema::curve_tool::CurveTool;
use occt_extrema::gcpnts::AbscissaPoint;
use occt_geom::{BSplineCurve, BezierCurve, CurveType, Geom2dAdaptorCurve, GeomAdaptorCurve, Shape};

use crate::ext_pc2d::ExtPC2d;
use crate::extrema2d::Curve2dTool;
use occt_gp::Pnt2d;
use occt_gp::{Circ, Elips, Hypr, Lin, Parab, Pnt, Vec3};

type ER<T> = occt_extrema::Result<T>;

/// Adaptor3d_Curve's IsClosed, Degree, NbPoles and IsRational on top of [`CurveTool`].
pub trait Curve3: CurveTool {
    fn is_closed(&self) -> ER<bool>;
    fn degree(&self) -> ER<i32>;
    fn nb_poles(&self) -> ER<i32>;
    fn is_rational(&self) -> ER<bool>;
    /// For an offset curve: its basis (through one trimming) is a hyperbola (GetCurvMaxParamVal of
    /// Extrema_GenExtCS / GenExtSS).
    fn offset_on_hyperbola(&self) -> ER<bool> {
        Ok(false)
    }
    /// Do `circle`, `bspline` and the like run as the curve does, at every parameter? Not on a surface of extrusion or
    /// revolution that is recognised as a plane or the like: they go by the parameters of the plane, and the surface has
    /// others.
    fn is_as_recognised(&self) -> bool {
        true
    }
    /// A copy with caches of its own for another thread, if there is one: without it the work stays on one thread.
    fn for_thread(&self) -> Option<Box<dyn Curve3 + Send>> {
        None
    }
}

impl Curve3 for GeomAdaptorCurve {
    fn is_closed(&self) -> ER<bool> {
        Ok(GeomAdaptorCurve::is_closed(self)?)
    }
    fn degree(&self) -> ER<i32> {
        Ok(GeomAdaptorCurve::degree(self)?)
    }
    fn nb_poles(&self) -> ER<i32> {
        Ok(GeomAdaptorCurve::nb_poles(self)?)
    }
    fn is_rational(&self) -> ER<bool> {
        Ok(GeomAdaptorCurve::is_rational(self))
    }
    fn offset_on_hyperbola(&self) -> ER<bool> {
        Ok(crate::gen_ext_cs::offset_on_hyperbola(GeomAdaptorCurve::offset_curve(self)?))
    }
    fn for_thread(&self) -> Option<Box<dyn Curve3 + Send>> {
        Some(Box::new(self.clone()))
    }
}

/// A `CurveAdaptor` (BRepAdaptor_Curve and friends) seen as an Extrema curve. The B-spline / Bezier forms are
/// built once, up front, so that `bspline()` / `bezier()` can lend them.
#[derive(Clone)]
pub struct AdCurve {
    c: CurveAdaptor,
    bspline: Option<BSplineCurve>,
    bezier: Option<BezierCurve>,
}

impl AdCurve {
    pub fn new(c: CurveAdaptor) -> crate::Result<AdCurve> {
        let bspline = if c.get_type() == CurveType::BSplineCurve { Some(c.bspline()?) } else { None };
        let bezier = if c.get_type() == CurveType::BezierCurve { Some(c.bezier()?) } else { None };
        Ok(AdCurve { c, bspline, bezier })
    }
    pub fn adaptor(&self) -> &CurveAdaptor {
        &self.c
    }
}

impl CurveTool for AdCurve {
    fn first_parameter(&self) -> f64 {
        self.c.first_parameter()
    }
    fn last_parameter(&self) -> f64 {
        self.c.last_parameter()
    }
    fn get_type(&self) -> CurveType {
        self.c.get_type()
    }
    fn nb_intervals(&self, s: Shape) -> ER<i32> {
        self.c.nb_intervals(s).map_err(occt_extrema::Error::from)
    }
    fn intervals(&self, s: Shape) -> ER<Vec<f64>> {
        self.c.intervals(s).map_err(occt_extrema::Error::from)
    }
    fn is_periodic(&self) -> ER<bool> {
        self.c.is_periodic().map_err(occt_extrema::Error::from)
    }
    fn period(&self) -> ER<f64> {
        self.c.period().map_err(occt_extrema::Error::from)
    }
    fn resolution(&self, r3d: f64) -> f64 {
        self.c.resolution(r3d).unwrap_or(0.0)
    }
    fn value(&self, u: f64) -> ER<Pnt> {
        self.c.d0(u).map_err(occt_extrema::Error::from)
    }
    fn d1(&self, u: f64) -> ER<(Pnt, Vec3)> {
        let r = self.c.d1(u).map_err(occt_extrema::Error::from)?;
        Ok((r.p, r.d1))
    }
    fn d2(&self, u: f64) -> ER<(Pnt, Vec3, Vec3)> {
        let r = self.c.d2(u).map_err(occt_extrema::Error::from)?;
        Ok((r.p, r.d1, r.d2))
    }
    fn dn(&self, u: f64, n: i32) -> ER<Vec3> {
        self.c.dn(u, n).map_err(occt_extrema::Error::from)
    }
    fn line(&self) -> ER<Lin> {
        self.c.line().map_err(occt_extrema::Error::from)
    }
    fn circle(&self) -> ER<Circ> {
        self.c.circle().map_err(occt_extrema::Error::from)
    }
    fn ellipse(&self) -> ER<Elips> {
        self.c.ellipse().map_err(occt_extrema::Error::from)
    }
    fn hyperbola(&self) -> ER<Hypr> {
        self.c.hyperbola().map_err(occt_extrema::Error::from)
    }
    fn parabola(&self) -> ER<Parab> {
        self.c.parabola().map_err(occt_extrema::Error::from)
    }
    fn bezier(&self) -> ER<&BezierCurve> {
        self.bezier.as_ref().ok_or(occt_extrema::Error::NoSuchObject("Adaptor3d_Curve::Bezier"))
    }
    fn bspline(&self) -> ER<&BSplineCurve> {
        self.bspline.as_ref().ok_or(occt_extrema::Error::NoSuchObject("Adaptor3d_Curve::BSpline"))
    }
}

impl Curve3 for AdCurve {
    fn is_closed(&self) -> ER<bool> {
        self.c.is_closed().map_err(occt_extrema::Error::from)
    }
    fn degree(&self) -> ER<i32> {
        self.c.degree().map_err(occt_extrema::Error::from)
    }
    fn nb_poles(&self) -> ER<i32> {
        self.c.nb_poles().map_err(occt_extrema::Error::from)
    }
    fn is_rational(&self) -> ER<bool> {
        self.c.is_rational().map_err(occt_extrema::Error::from)
    }
    fn is_as_recognised(&self) -> bool {
        let on_surface = match &self.c {
            CurveAdaptor::OnSurface(c) => Some(&**c),
            CurveAdaptor::Transformed(c) => c.curve_on_surface(),
            CurveAdaptor::BRep(c) => c.curve_on_surface(),
            CurveAdaptor::Geom(_) | CurveAdaptor::Comp(_) | CurveAdaptor::Spine(_) => None,
        };
        let surface = on_surface.and_then(CurveOnSurface::get_surface);
        surface.is_none_or(|s| s.get_type().is_ok_and(|t| t == s.eval_type()))
    }
    fn for_thread(&self) -> Option<Box<dyn Curve3 + Send>> {
        Some(Box::new(self.clone()))
    }
}

/// Adaptor2d_Curve2d's IsClosed, Degree, NbPoles and IsRational on top of [`Curve2dTool`].
pub trait Curve2: Curve2dTool {
    fn is_closed(&self) -> crate::Result<bool>;
    fn degree(&self) -> crate::Result<i32>;
    fn nb_poles(&self) -> crate::Result<i32>;
    fn is_rational(&self) -> crate::Result<bool>;
    /// GCPnts_AbscissaPoint::Length(C)
    fn length(&self) -> crate::Result<f64>;
}

impl Curve2 for Geom2dAdaptorCurve {
    fn is_closed(&self) -> crate::Result<bool> {
        Ok(Geom2dAdaptorCurve::is_closed(self)?)
    }
    fn degree(&self) -> crate::Result<i32> {
        Ok(Geom2dAdaptorCurve::degree(self)?)
    }
    fn nb_poles(&self) -> crate::Result<i32> {
        Ok(Geom2dAdaptorCurve::nb_poles(self)?)
    }
    fn is_rational(&self) -> crate::Result<bool> {
        Ok(Geom2dAdaptorCurve::is_rational(self))
    }
    fn length(&self) -> crate::Result<f64> {
        Ok(AbscissaPoint::length_all(self, None)?)
    }
}

/// A 2D curve seen by the dimension-generic curve/curve code (Extrema_ECC2d).
pub struct Cv2<'a, C: Curve2 + ?Sized>(pub &'a C);

impl<C: Curve2 + ?Sized> crate::gen_ext_cc::CcCurve for Cv2<'_, C> {
    const DIM: usize = 2;
    fn cc_first(&self) -> f64 {
        self.0.first_parameter()
    }
    fn cc_last(&self) -> f64 {
        self.0.last_parameter()
    }
    fn cc_type(&self) -> CurveType {
        self.0.get_type()
    }
    fn cc_nb_intervals(&self, s: Shape) -> crate::Result<i32> {
        self.0.nb_intervals(s)
    }
    fn cc_intervals(&self, s: Shape) -> crate::Result<Vec<f64>> {
        self.0.intervals(s)
    }
    fn cc_resolution(&self, r: f64) -> f64 {
        self.0.resolution(r)
    }
    fn cc_is_closed(&self) -> crate::Result<bool> {
        self.0.is_closed()
    }
    fn cc_length(&self) -> crate::Result<f64> {
        self.0.length()
    }
    fn cc_d0(&self, u: f64) -> crate::Result<[f64; 3]> {
        let p = self.0.value(u)?;
        Ok([p.x(), p.y(), 0.0])
    }
    fn cc_d1(&self, u: f64) -> crate::Result<([f64; 3], [f64; 3])> {
        let (p, d) = self.0.d1(u)?;
        Ok(([p.x(), p.y(), 0.0], [d.x(), d.y(), 0.0]))
    }
    fn cc_d2(&self, u: f64) -> crate::Result<([f64; 3], [f64; 3], [f64; 3])> {
        let (p, d, d2) = self.0.d2(u)?;
        Ok(([p.x(), p.y(), 0.0], [d.x(), d.y(), 0.0], [d2.x(), d2.y(), 0.0]))
    }
    fn cc_projector<'s>(
        &'s self,
        lo: f64,
        hi: f64,
    ) -> crate::Result<crate::gen_ext_cc::Projector<'s>> {
        let mut e = ExtPC2d::initialized(self.0, lo, hi, 1.0e-10)?;
        Ok(Box::new(move |p: &[f64; 3]| {
            let mut d = f64::MAX;
            e.perform(&Pnt2d::new(p[0], p[1]))?;
            if e.is_done() && e.nb_ext()? != 0 {
                for i in 1..=e.nb_ext()? {
                    let di = e.square_distance(i)?;
                    if di < d {
                        d = di;
                    }
                }
            }
            Ok(d)
        }))
    }
}
