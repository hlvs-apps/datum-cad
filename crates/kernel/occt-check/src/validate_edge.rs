// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! BRepLib_ValidateEdge, BRepLib_CheckCurveOnSurface and BRepCheck::PrecCurve / PrecSurface: the deviation between an
//! edge's reference curve and one of its curves on a surface, sampled at 23 parameters or (exact method) looked for by
//! GeomLib_CheckCurveOnSurface.

use crate::error::{Error, Result};
use crate::locate_ext_pc::LocateExtPC;
use crate::tool::curve_on_surface;
use occt_approx2::check_curve_on_surface::CheckCurveOnSurface;
use occt_brepadaptor::{BRepAdaptorCurve, Curve2dAdaptor, CurveAdaptor, CurveOnSurface, SurfaceAdaptor};
use occt_geom::{CurveType, Geom2dAdaptorCurve, GeomAdaptorSurface, SurfaceType};
use occt_gp::precision;
use occt_topo::brep::tool as bt;
use occt_topo::{Edge, Face};

/// BRepCheck::PrecCurve: for an ellipse, the largest Epsilon of its centre coordinates and radii; else RealEpsilon.
pub fn prec_curve(c: &CurveAdaptor) -> Result<f64> {
    let mut a_xe_max = precision::REAL_EPSILON;
    if c.get_type() == CurveType::Ellipse {
        let el = c.ellipse()?;
        let loc = el.location();
        let mut x = [loc.x(), loc.y(), loc.z(), el.major_radius(), el.minor_radius()];
        a_xe_max = -1.;
        for xi in x.iter_mut() {
            if *xi < 0. {
                *xi = -*xi;
            }
            let xe = occt_bspl::epsilon(*xi);
            if xe > a_xe_max {
                a_xe_max = xe;
            }
        }
    }
    Ok(a_xe_max)
}

/// BRepCheck::PrecSurface: for a cone, the largest Epsilon of its apex-side location coordinates and reference radius;
/// else RealEpsilon.
pub fn prec_surface(s: &SurfaceAdaptor) -> Result<f64> {
    let mut a_xe_max = precision::REAL_EPSILON;
    if s.get_type()? == SurfaceType::Cone {
        let cone = s.cone()?;
        let loc = cone.location();
        let mut x = [loc.x(), loc.y(), loc.z(), cone.ref_radius()];
        a_xe_max = -1.;
        for xi in x.iter_mut() {
            if *xi < 0. {
                *xi = -*xi;
            }
            let xe = occt_bspl::epsilon(*xi);
            if xe > a_xe_max {
                a_xe_max = xe;
            }
        }
    }
    Ok(a_xe_max)
}

/// BRepLib_ValidateEdge
pub struct ValidateEdge<'a> {
    reference: &'a CurveAdaptor,
    other: &'a CurveOnSurface,
    same_parameter: bool,
    control_points_number: i32,
    tolerance_for_checking: f64,
    calculated_distance: f64,
    exit_if_tolerance_exceeded: bool,
    is_done: bool,
    is_exact_method: bool,
}

impl<'a> ValidateEdge<'a> {
    /// BRepLib_ValidateEdge(ReferenceCurve, OtherCurve, SameParameter): 22 control intervals.
    pub fn new(reference: &'a CurveAdaptor, other: &'a CurveOnSurface, same_parameter: bool) -> Self {
        ValidateEdge {
            reference,
            other,
            same_parameter,
            control_points_number: 22,
            tolerance_for_checking: 0.,
            calculated_distance: 0.,
            exit_if_tolerance_exceeded: false,
            is_done: false,
            is_exact_method: false,
        }
    }

    pub fn set_control_points_number(&mut self, n: i32) {
        self.control_points_number = n;
    }
    pub fn set_exact_method(&mut self, b: bool) {
        self.is_exact_method = b;
    }
    pub fn is_exact_method(&self) -> bool {
        self.is_exact_method
    }
    pub fn is_done(&self) -> bool {
        self.is_done
    }

    fn correct_tolerance(&self, tol: f64) -> Result<f64> {
        let s = self.other.get_surface().ok_or(Error::Failure("Adaptor3d_CurveOnSurface without surface"))?;
        let cp = prec_curve(self.reference)?;
        let sp = prec_surface(s)?;
        let delta = if cp > sp { cp } else { sp };
        Ok(tol + delta)
    }

    /// SetExitIfToleranceExceeded(Tol): stop sampling as soon as the deviation passes Tol + the precision.
    pub fn set_exit_if_tolerance_exceeded(&mut self, tol: f64) -> Result<()> {
        self.exit_if_tolerance_exceeded = true;
        self.tolerance_for_checking = self.correct_tolerance(tol)?;
        Ok(())
    }

    /// CheckTolerance(Tol): Tol + the precision is above the computed deviation.
    pub fn check_tolerance(&self, tol: f64) -> Result<bool> {
        Ok(self.correct_tolerance(tol)? > self.calculated_distance)
    }

    /// GetMaxDistance(): the deviation times 1.00001.
    pub fn get_max_distance(&self) -> f64 {
        self.calculated_distance * 1.00001
    }

    /// The computed deviation itself (OCCT's private myCalculatedDistance).
    pub fn calculated_distance(&self) -> f64 {
        self.calculated_distance
    }

    /// UpdateTolerance(Tol): raise Tol to the deviation times 1.00001.
    pub fn update_tolerance(&self, tol: &mut f64) {
        let c = self.calculated_distance * 1.00001;
        if c > *tol {
            *tol = c;
        }
    }

    /// Process()
    pub fn process(&mut self) -> Result<()> {
        if self.is_exact_method && self.same_parameter {
            self.process_exact();
            Ok(())
        } else {
            self.process_approx()
        }
    }

    /// processExact(): the early exit has no effect here.
    fn process_exact(&mut self) {
        let mut check = CheckCurveOnSurface::new(self.reference, precision::p_confusion());
        check.perform(self.other);
        self.is_done = check.is_done();
        if self.is_done {
            self.calculated_distance = check.max_distance();
        }
    }

    fn process_approx(&mut self) -> Result<()> {
        self.is_done = true;
        let sq_tol = self.tolerance_for_checking * self.tolerance_for_checking;
        let rf = self.reference.first_parameter();
        let rl = self.reference.last_parameter();
        let of = self.other.first_parameter();
        let ol = self.other.last_parameter();
        let mut max_sq = 0.;
        let n = if self.control_points_number < 1 { 1 } else { self.control_points_number };
        let is_projection = !self.same_parameter
            || (of - rf).abs() > precision::p_confusion()
            || (ol - rl).abs() > precision::p_confusion();
        if !is_projection {
            for i in 0..=n {
                let prm = ((n - i) as f64 * rf + i as f64 * rl) / n as f64;
                let rp = self.reference.value(prm)?;
                let op = self.other.value(prm)?;
                let d = rp.square_distance(&op);
                if d > max_sq {
                    max_sq = d;
                }
                if self.exit_if_tolerance_exceeded && max_sq > sq_tol {
                    self.calculated_distance = max_sq.sqrt();
                    return Ok(());
                }
            }
        } else {
            let rp = self.reference.value(rf)?;
            let op = self.other.value(of)?;
            let d = rp.square_distance(&op);
            if d > max_sq {
                max_sq = d;
            }
            if self.exit_if_tolerance_exceeded && max_sq > sq_tol {
                self.calculated_distance = max_sq.sqrt();
                return Ok(());
            }
            let rp = self.reference.value(rl)?;
            let op = self.other.value(ol)?;
            let d = rp.square_distance(&op);
            if d > max_sq {
                max_sq = d;
            }
            if self.exit_if_tolerance_exceeded && max_sq > sq_tol {
                self.calculated_distance = max_sq.sqrt();
                return Ok(());
            }
            let other_adaptor = CurveAdaptor::OnSurface(Box::new(self.other.clone()));
            let mut ref_ext = LocateExtPC::new(self.reference, rf, rl, self.reference.resolution(precision::confusion())?)?;
            let mut oth_ext =
                LocateExtPC::new(&other_adaptor, of, ol, other_adaptor.resolution(precision::confusion())?)?;
            for i in 1..n {
                let rparam = ((n - i) as f64 * rf + i as f64 * rl) / n as f64;
                let rpt = self.reference.value(rparam)?;
                let oparam = ((n - i) as f64 * of + i as f64 * ol) / n as f64;
                let opt = other_adaptor.value(oparam)?;
                ref_ext.perform(&opt, rparam)?;
                if ref_ext.is_done() {
                    if ref_ext.square_distance()? > max_sq {
                        max_sq = ref_ext.square_distance()?;
                    }
                    if self.exit_if_tolerance_exceeded && max_sq > sq_tol {
                        self.calculated_distance = max_sq.sqrt();
                        return Ok(());
                    }
                } else {
                    self.is_done = false;
                    return Ok(());
                }
                oth_ext.perform(&rpt, oparam)?;
                if oth_ext.is_done() {
                    if oth_ext.square_distance()? > max_sq {
                        max_sq = oth_ext.square_distance()?;
                    }
                    if self.exit_if_tolerance_exceeded && max_sq > sq_tol {
                        self.calculated_distance = max_sq.sqrt();
                        return Ok(());
                    }
                } else {
                    self.is_done = false;
                    return Ok(());
                }
            }
        }
        self.calculated_distance = max_sq.sqrt();
        Ok(())
    }
}

/// BRepLib_CheckCurveOnSurface: the largest distance between an edge's 3D curve and its curve (on a seam: the worse of
/// its two curves) on a face. Not meant for edges that are not SameParameter.
#[derive(Clone, Debug)]
pub struct EdgeOnFace {
    geom: CheckCurveOnSurface,
    curve: Option<CurveOnSurface>,
    curve2: Option<CurveOnSurface>,
}

impl EdgeOnFace {
    /// Init(E, F). Without a curve to compare, `perform` ends with error status 1.
    pub fn new(edge: &Edge, face: &Face) -> Result<EdgeOnFace> {
        let mut r = EdgeOnFace { geom: CheckCurveOnSurface::default(), curve: None, curve2: None };
        if edge.is_null() || face.is_null() || bt::degenerated(edge) || !bt::is_geometric_edge(edge) {
            return Ok(r);
        }
        let null = Error::Failure("Standard_NullObject: BRepLib_CheckCurveOnSurface::Init");
        let c3 = CurveAdaptor::BRep(Box::new(BRepAdaptorCurve::new(edge)?));
        let surface = SurfaceAdaptor::Geom(GeomAdaptorSurface::new(&bt::surface_transformed(face)?.ok_or(null)?)?);
        let on_face = |e: &Edge| -> Result<CurveOnSurface> {
            let (pc, f, l) = curve_on_surface(e, face)?;
            let pc = Geom2dAdaptorCurve::with_bounds(&pc.ok_or(null)?, f, l)?;
            Ok(CurveOnSurface::new(Curve2dAdaptor::Geom(pc), surface.clone())?)
        };
        r.curve = Some(on_face(edge)?);
        if bt::is_closed_on_face(edge, face) {
            r.curve2 = Some(on_face(&Edge::from_shape_unchecked(edge.as_shape().reversed()))?);
        }
        r.geom = CheckCurveOnSurface::new(&c3, precision::p_confusion());
        Ok(r)
    }

    /// Perform()
    pub fn perform(&mut self) {
        let Some(curve) = &self.curve else {
            // GeomLib_CheckCurveOnSurface::Perform without a curve: error status 1.
            self.geom.fail_without_curve();
            return;
        };
        self.geom.perform(curve);
        if self.geom.error_status() != 0 {
            return;
        }
        if let Some(curve2) = &self.curve2 {
            let first = self.geom.clone();
            self.geom.perform(curve2);
            if self.geom.error_status() == 0 && first.max_distance() > self.geom.max_distance() {
                self.geom = first;
            }
        }
    }

    /// 0: done, 1: no curve or surface, 2: the 2D curve does not cover the range of the 3D one, 3: failed.
    pub fn error_status(&self) -> i32 {
        self.geom.error_status()
    }
    pub fn is_done(&self) -> bool {
        self.geom.is_done()
    }
    pub fn max_distance(&self) -> f64 {
        self.geom.max_distance()
    }
    pub fn max_parameter(&self) -> f64 {
        self.geom.max_parameter()
    }
}
