// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! GeomPlate_CurveConstraint and GeomPlate_PointConstraint: what a plate surface has to go through.
//!
//! The order of a constraint is -1 (none, the curve only helps to find the initial surface), 0 (G0), 1 (G1) or 2 (G2).

use crate::continuity::LocalProps;
use crate::error::{Error, Result};
use occt_approx2::approx_curve::ApproxCurve2d;
use occt_brepadaptor::{Curve2dAdaptor, CurveAdaptor, CurveOnSurface, SurfaceAdaptor};
use occt_brepbuilder2::gcpnts::AbscissaPoint;
use occt_geom::geom2d::{Curve2d, HCurve2d};
use occt_geom::{GeomSurface, HSurface, Shape, SurfD1, SurfD2};
use occt_geomfill::law::{LawFunc, LawFunction};
use occt_gp::{Pnt, Pnt2d, Vec3, XYZ};
use std::cell::RefCell;
use std::sync::Arc;

/// The boundary of a GeomPlate_CurveConstraint.
#[derive(Clone, Debug)]
enum Boundary {
    /// myFrontiere, and the surface on which local properties are taken.
    OnSurface(Box<CurveOnSurface>, HSurface),
    /// my3dCurve.
    Free(CurveAdaptor),
}

/// A tolerance, or a law of it along the curve.
#[derive(Clone, Debug)]
enum Criterion {
    Constant(f64),
    Law(RefCell<LawFunc>),
}

impl Criterion {
    fn value(&self, u: f64) -> Result<f64> {
        match self {
            Criterion::Constant(v) => Ok(*v),
            Criterion::Law(law) => Ok(law.borrow_mut().value(u)?),
        }
    }
}

/// GeomPlate_CurveConstraint.
#[derive(Clone, Debug)]
pub struct CurveConstraint {
    boundary: Boundary,
    nb_points: i32,
    order: i32,
    g0_crit: Criterion,
    g1_crit: Criterion,
    g2_crit: Criterion,
    lprop_tol: f64,
    curve2d: Option<HCurve2d>,
    h_curve2d: Option<Curve2dAdaptor>,
    tol_u: f64,
    tol_v: f64,
}

const ON_SURFACE: Error = Error::Failure("GeomPlate_CurveConstraint.cxx : Curve must be on a Surface");

impl CurveConstraint {
    /// GeomPlate_CurveConstraint(Boundary, Order, NPt, TolDist, TolAng, TolCurv). OCCT's defaults are 10, 0.0001, 0.01 and
    /// 0.1. A curve on a surface can have a tangent plane and a curvature; its surface is a GeomAdaptor_Surface.
    pub fn new(boundary: CurveAdaptor, order: i32, n_pt: i32, tol_dist: f64, tol_ang: f64, tol_curv: f64) -> Result<Self> {
        let boundary = match boundary {
            CurveAdaptor::OnSurface(c) => {
                let surf = match c.get_surface() {
                    Some(SurfaceAdaptor::Geom(s)) => s.surface().cloned(),
                    _ => None,
                };
                let surf = surf.ok_or(Error::Failure("GeomPlate_CurveConstraint : Surface must be GeomAdaptor_Surface"))?;
                Boundary::OnSurface(c, surf)
            }
            c => Boundary::Free(c),
        };
        Self::with_boundary(boundary, order, n_pt, tol_dist, tol_ang, tol_curv)
    }

    /// The same for a curve on any surface adaptor; `surf` is the surface behind it (BRepFill_CurveConstraint).
    pub fn on_surface(boundary: CurveOnSurface, surf: HSurface, order: i32, n_pt: i32, tol_dist: f64, tol_ang: f64, tol_curv: f64) -> Result<Self> {
        Self::with_boundary(Boundary::OnSurface(Box::new(boundary), surf), order, n_pt, tol_dist, tol_ang, tol_curv)
    }

    fn with_boundary(boundary: Boundary, order: i32, n_pt: i32, tol_dist: f64, tol_ang: f64, tol_curv: f64) -> Result<Self> {
        if !(-1..=2).contains(&order) {
            return Err(Error::Failure("GeomPlate : The continuity is not G0 G1 or G2"));
        }
        Ok(CurveConstraint {
            boundary,
            nb_points: n_pt,
            order,
            g0_crit: Criterion::Constant(tol_dist),
            g1_crit: Criterion::Constant(tol_ang),
            g2_crit: Criterion::Constant(tol_curv),
            lprop_tol: tol_dist,
            curve2d: None,
            h_curve2d: None,
            tol_u: 0.,
            tol_v: 0.,
        })
    }

    fn frontiere(&self) -> Result<(&CurveOnSurface, &HSurface)> {
        match &self.boundary {
            Boundary::OnSurface(c, s) => Ok((c, s)),
            Boundary::Free(_) => Err(ON_SURFACE),
        }
    }

    pub fn set_order(&mut self, order: i32) {
        self.order = order;
    }
    pub fn order(&self) -> i32 {
        self.order
    }
    pub fn nb_points(&self) -> i32 {
        self.nb_points
    }
    pub fn set_nb_points(&mut self, new_nb: i32) {
        self.nb_points = new_nb;
    }

    /// SetG0Criterion: the distance allowed along the curve.
    pub fn set_g0_criterion(&mut self, law: LawFunc) {
        self.g0_crit = Criterion::Law(RefCell::new(law));
    }
    /// SetG1Criterion: the angle allowed along the curve.
    pub fn set_g1_criterion(&mut self, law: LawFunc) -> Result<()> {
        self.frontiere()?;
        self.g1_crit = Criterion::Law(RefCell::new(law));
        Ok(())
    }
    /// SetG2Criterion: the difference of curvature allowed along the curve.
    pub fn set_g2_criterion(&mut self, law: LawFunc) -> Result<()> {
        self.frontiere()?;
        self.g2_crit = Criterion::Law(RefCell::new(law));
        Ok(())
    }
    pub fn g0_criterion(&self, u: f64) -> Result<f64> {
        self.g0_crit.value(u)
    }
    pub fn g1_criterion(&self, u: f64) -> Result<f64> {
        self.frontiere()?;
        self.g1_crit.value(u)
    }
    pub fn g2_criterion(&self, u: f64) -> Result<f64> {
        self.frontiere()?;
        self.g2_crit.value(u)
    }

    pub fn first_parameter(&self) -> f64 {
        match (&self.h_curve2d, &self.boundary) {
            (Some(c), _) => c.first_parameter(),
            (_, Boundary::OnSurface(c, _)) => c.first_parameter(),
            (_, Boundary::Free(c)) => c.first_parameter(),
        }
    }
    pub fn last_parameter(&self) -> f64 {
        match (&self.h_curve2d, &self.boundary) {
            (Some(c), _) => c.last_parameter(),
            (_, Boundary::OnSurface(c, _)) => c.last_parameter(),
            (_, Boundary::Free(c)) => c.last_parameter(),
        }
    }
    pub fn length(&self) -> Result<f64> {
        Ok(AbscissaPoint::length_all(&self.curve3d(), None)?)
    }

    /// Curve3d().
    pub fn curve3d(&self) -> CurveAdaptor {
        match &self.boundary {
            Boundary::OnSurface(c, _) => CurveAdaptor::OnSurface(c.clone()),
            Boundary::Free(c) => c.clone(),
        }
    }

    /// The place on the surface of the boundary, and that surface.
    fn on_boundary(&self, u: f64) -> Result<(Pnt2d, &SurfaceAdaptor)> {
        let (c, _) = self.frontiere()?;
        match (c.get_curve(), c.get_surface()) {
            (Some(c2d), Some(s)) => Ok((c2d.value(u)?, s)),
            _ => Err(ON_SURFACE),
        }
    }

    pub fn d0(&self, u: f64) -> Result<Pnt> {
        match &self.boundary {
            Boundary::Free(c) => Ok(c.d0(u)?),
            Boundary::OnSurface(..) => {
                let (p, s) = self.on_boundary(u)?;
                Ok(s.d0(p.x(), p.y())?)
            }
        }
    }
    /// D1: the first derivatives of the surface of the boundary.
    pub fn d1(&self, u: f64) -> Result<SurfD1> {
        let (p, s) = self.on_boundary(u)?;
        Ok(s.d1(p.x(), p.y())?)
    }
    /// D2: the second derivatives too.
    pub fn d2(&self, u: f64) -> Result<SurfD2> {
        let (p, s) = self.on_boundary(u)?;
        Ok(s.d2(p.x(), p.y())?)
    }
    /// LPropSurf(U).
    pub(crate) fn lprop_surf(&self, u: f64) -> Result<LocalProps> {
        let (p, _) = self.on_boundary(u)?;
        let (_, surf) = self.frontiere()?;
        Ok(LocalProps::new(surf.d2(p.x(), p.y())?, self.lprop_tol))
    }

    /// Curve2dOnSurf(): the curve on the initial surface.
    pub fn curve2d_on_surf(&self) -> Result<Option<HCurve2d>> {
        match (&self.curve2d, &self.h_curve2d) {
            (None, Some(c)) => {
                let max_seg = 20 + c.nb_intervals(Shape::C3)?;
                let appr = ApproxCurve2d::new(c, c.first_parameter(), c.last_parameter(), self.tol_u, self.tol_v, Shape::C1, 10, max_seg)?;
                Ok(appr.curve().map(|b| Arc::new(Curve2d::BSpline(b.clone()))))
            }
            (c, _) => Ok(c.clone()),
        }
    }
    pub fn set_curve2d_on_surf(&mut self, curve: Option<HCurve2d>) {
        self.curve2d = curve;
    }
    /// ProjectedCurve().
    pub fn projected_curve(&self) -> Option<&Curve2dAdaptor> {
        self.h_curve2d.as_ref()
    }
    pub fn set_projected_curve(&mut self, curve: Curve2dAdaptor, tol_u: f64, tol_v: f64) {
        self.h_curve2d = Some(curve);
        self.tol_u = tol_u;
        self.tol_v = tol_v;
    }
}

/// GeomPlate_PointConstraint.
#[derive(Clone, Debug)]
pub struct PointConstraint {
    order: i32,
    /// The surface on which the point lies, with its place there.
    surf: Option<(HSurface, f64, f64)>,
    d2: SurfD2,
    lprop_tol: f64,
    tol_dist: f64,
    tol_ang: f64,
    tol_curv: f64,
    pt2d: Option<Pnt2d>,
}

impl PointConstraint {
    /// GeomPlate_PointConstraint(Pt, Order, TolDist): order -1 or 0. OCCT also lets 1 pass.
    pub fn new(pt: Pnt, order: i32, tol_dist: f64) -> Result<Self> {
        if !(-1..=1).contains(&order) {
            return Err(Error::Failure("GeomPlate_PointConstraint : the constraint must 0 or -1 with a point"));
        }
        let null = Vec3(XYZ::new(0., 0., 0.));
        Ok(PointConstraint {
            order,
            surf: None,
            d2: SurfD2 { p: pt, d1u: null, d1v: null, d2u: null, d2v: null, d2uv: null },
            lprop_tol: tol_dist,
            tol_dist,
            tol_ang: 0.,
            tol_curv: 0.,
            pt2d: None,
        })
    }

    /// GeomPlate_PointConstraint(U, V, Surf, Order, TolDist, TolAng, TolCurv).
    pub fn on_surface(u: f64, v: f64, surf: HSurface, order: i32, tol_dist: f64, tol_ang: f64, tol_curv: f64) -> Result<Self> {
        let d2 = surf.d2(u, v)?;
        Ok(PointConstraint { order, surf: Some((surf, u, v)), d2, lprop_tol: tol_dist, tol_dist, tol_ang, tol_curv, pt2d: None })
    }

    pub fn set_order(&mut self, order: i32) {
        self.order = order;
    }
    pub fn order(&self) -> i32 {
        self.order
    }
    pub fn set_g0_criterion(&mut self, tol_dist: f64) {
        self.tol_dist = tol_dist;
    }
    pub fn set_g1_criterion(&mut self, tol_ang: f64) {
        self.tol_ang = tol_ang;
    }
    pub fn set_g2_criterion(&mut self, tol_curv: f64) {
        self.tol_curv = tol_curv;
    }
    pub fn g0_criterion(&self) -> f64 {
        self.tol_dist
    }
    pub fn g1_criterion(&self) -> f64 {
        self.tol_ang
    }
    pub fn g2_criterion(&self) -> f64 {
        self.tol_curv
    }
    /// D0, D1 and D2.
    pub fn d2(&self) -> &SurfD2 {
        &self.d2
    }
    pub fn has_pnt2d_on_surf(&self) -> bool {
        self.pt2d.is_some()
    }
    pub fn set_pnt2d_on_surf(&mut self, pnt2d: Pnt2d) {
        self.pt2d = Some(pnt2d);
    }
    /// Pnt2dOnSurf(): the origin as long as none is set.
    pub fn pnt2d_on_surf(&self) -> Pnt2d {
        self.pt2d.unwrap_or_default()
    }
    /// LPropSurf().
    pub(crate) fn lprop_surf(&self) -> Result<LocalProps> {
        let (surf, u, v) = self.surf.as_ref().ok_or(Error::Failure("GeomPlate_PointConstraint: no surface"))?;
        Ok(LocalProps::new(surf.d2(*u, *v)?, self.lprop_tol))
    }
}
