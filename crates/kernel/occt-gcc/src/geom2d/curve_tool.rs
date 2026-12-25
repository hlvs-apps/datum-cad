// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! Geom2dGcc_QualifiedCurve, Geom2dGcc_CurveTool, and the calls into Extrema and Geom2dInt that the classes share.

use crate::ent::Position;
use crate::error::Result;
use occt_extrema2::ext_pc2d::ExtPC2d;
use occt_geom::{Adaptor2dCurve, Geom2dAdaptorCurve};
use occt_gp::{Pnt2d, Vec2d};
use occt_int2d::curve_tool::CurveTool;
use occt_int2d::ginter::conic_curve_gen;
use occt_int2d::{Conic2d, Domain, Intersection};

/// Geom2dGcc_QualifiedCurve and Geom2dGcc_QCurve: a curve and the side the solution lies on.
#[derive(Clone, Copy, Debug)]
pub struct QualifiedCurve<'a> {
    qualified: &'a Geom2dAdaptorCurve,
    qualifier: Position,
}

impl<'a> QualifiedCurve<'a> {
    pub fn new(qualified: &'a Geom2dAdaptorCurve, qualifier: Position) -> QualifiedCurve<'a> {
        QualifiedCurve { qualified, qualifier }
    }
    /// Geom2dGcc::Unqualified
    pub fn unqualified(qualified: &'a Geom2dAdaptorCurve) -> QualifiedCurve<'a> {
        QualifiedCurve::new(qualified, Position::Unqualified)
    }
    /// Geom2dGcc::Enclosing
    pub fn enclosing(qualified: &'a Geom2dAdaptorCurve) -> QualifiedCurve<'a> {
        QualifiedCurve::new(qualified, Position::Enclosing)
    }
    /// Geom2dGcc::Enclosed
    pub fn enclosed(qualified: &'a Geom2dAdaptorCurve) -> QualifiedCurve<'a> {
        QualifiedCurve::new(qualified, Position::Enclosed)
    }
    /// Geom2dGcc::Outside
    pub fn outside(qualified: &'a Geom2dAdaptorCurve) -> QualifiedCurve<'a> {
        QualifiedCurve::new(qualified, Position::Outside)
    }
    /// Qualified()
    pub fn qualified(&self) -> &'a Geom2dAdaptorCurve {
        self.qualified
    }
    /// Qualifier()
    pub fn qualifier(&self) -> Position {
        self.qualifier
    }
    pub fn is_unqualified(&self) -> bool {
        self.qualifier == Position::Unqualified
    }
    pub fn is_enclosing(&self) -> bool {
        self.qualifier == Position::Enclosing
    }
    pub fn is_enclosed(&self) -> bool {
        self.qualifier == Position::Enclosed
    }
    pub fn is_outside(&self) -> bool {
        self.qualifier == Position::Outside
    }
}

/// Geom2dGcc_CurveTool::EpsX
pub(super) fn eps_x(c: &Geom2dAdaptorCurve, tol: f64) -> f64 {
    c.resolution(tol)
}
/// Geom2dGcc_CurveTool::NbSamples
pub(super) fn nb_samples(_: &Geom2dAdaptorCurve) -> i32 {
    20
}
/// Geom2dGcc_CurveTool::D1
pub(super) fn d1(c: &Geom2dAdaptorCurve, u: f64) -> Result<(Pnt2d, Vec2d)> {
    let r = c.d1(u)?;
    Ok((r.p, r.d1))
}
/// Geom2dGcc_CurveTool::D2
pub(super) fn d2(c: &Geom2dAdaptorCurve, u: f64) -> Result<(Pnt2d, Vec2d, Vec2d)> {
    let r = c.d2(u)?;
    Ok((r.p, r.d1, r.d2))
}

/// Extrema_ExtPC2d(P, C, Uinf, Usup, TolF)
pub(super) fn ext_pc2d<'a>(
    p: &Pnt2d,
    c: &'a Geom2dAdaptorCurve,
    uinf: f64,
    usup: f64,
    tol_f: f64,
) -> Result<ExtPC2d<'a, Geom2dAdaptorCurve>> {
    Ok(ExtPC2d::with_range(p, c, uinf, usup, tol_f)?)
}

/// Geom2dInt_TheIntConicCurveOfGInter(Conic, D1, PCurve, D2, TolConf, Tol)
pub(super) fn int_conic_curve(
    conic: &Conic2d,
    d1: &Domain,
    c2: &dyn Adaptor2dCurve,
    d2: &Domain,
    tol_conf: f64,
    tol: f64,
) -> Result<Intersection> {
    Ok(conic_curve_gen(conic, d1, &CurveTool(c2), d2, tol_conf, tol, false)?)
}
