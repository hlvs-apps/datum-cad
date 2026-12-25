// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! ShapeUpgrade_FixSmallCurves and ShapeUpgrade_FixSmallBezierCurves: one curve in the place of several short ones.

use std::sync::Arc;

use occt_approx2::approx_curve::ApproxCurve3d;
use occt_brepadaptor::CurveAdaptor;
use occt_geom::{GeomAdaptorCurve, GeomAdaptorSurface, Shape as Continuity};
use occt_projapprox::geom2d_convert_approx::ApproxCurve2dConvert;
use occt_shapeanalysis::prelude::*;
use occt_shapeanalysis::shape_analysis::ShapeAnalysisEdge;

use crate::edge_divide::{HSplitCurve2d, HSplitCurve3d};
use crate::split_curve::{trimmed, trimmed2d};
use crate::Result;

/// The curves that take the place of a run of short ones.
#[derive(Default)]
pub struct Joined {
    pub curve3d: Option<HCurve>,
    pub curve2d: Option<HCurve2d>,
    /// The second curve of a seam.
    pub reversed: Option<HCurve2d>,
}

/// What Approx works on.
pub struct SmallCurves<'a> {
    pub edge: &'a Edge,
    pub face: &'a Face,
    pub precision: f64,
    pub split3d: &'a HSplitCurve3d,
    pub split2d: &'a HSplitCurve2d,
}

impl SmallCurves<'_> {
    /// ShapeUpgrade_FixSmallBezierCurves::Approx: the edge between two parameters as one Bezier curve, where that is
    /// possible within the precision. (ShapeUpgrade_FixSmallCurves::Approx does nothing.)
    pub fn approx_bezier(&self, mut first: f64, mut last: f64) -> Result<Option<Joined>> {
        let sae = ShapeAnalysisEdge::new();
        let mut out = Joined::default();
        if let (Some(c), f, l) = sae.curve3d(self.edge, false) {
            (first, last) = inside(first, last, f, l);
            let t = trimmed(&c, first, last)?;
            // What is thrown here is caught, and the curves stay as they are.
            match self.one_curve(&t, first, last) {
                Ok(Piece::Several) | Err(_) => return Ok(None),
                Ok(Piece::One(c)) => out.curve3d = Some(c),
                Ok(Piece::None) => {}
            }
        }
        if self.face.is_null() {
            return Ok(Some(out));
        }
        let Some(s) = bt::surface(self.face).0 else { return Ok(Some(out)) };
        let ads = GeomAdaptorSurface::new(&s)?;
        let (pu, pv) = (ads.u_resolution(self.precision), ads.v_resolution(self.precision));
        let prec = if pu < pv { pv } else { pu };
        let (c2, f, l) = sae.pcurve_face(self.edge, self.face, false);
        if let Some(c) = c2 {
            (first, last) = inside(first, last, f, l);
            let t = trimmed2d(&c, first, last)?;
            let approx = ApproxCurve2dConvert::from_geom(&t, prec, t.continuity(), 1, 9);
            match approx.map_err(Into::into).and_then(|a| self.one_curve2d(&a, first, last, Status::Fail, true)) {
                Ok(Piece::Several) | Err(_) => return Ok(None),
                Ok(Piece::One(c)) => out.curve2d = Some(c),
                Ok(Piece::None) => {}
            }
        }
        if bt::is_closed_on_face(self.edge, self.face) {
            let reversed = as_e(&self.edge.as_shape().reversed());
            if let (Some(c), ..) = sae.pcurve_face(&reversed, self.face, false) {
                // OCCT compares the wrong way round here.
                if first > f {
                    first = f;
                }
                if last > l {
                    last = l;
                }
                let t = trimmed2d(&c, first, last)?;
                // This approximation stands outside of the block that catches.
                let approx = ApproxCurve2dConvert::from_geom(&t, prec, t.continuity(), 1, 9)?;
                match self.one_curve2d(&approx, first, last, Status::Done, false) {
                    Ok(Piece::Several) | Err(_) => return Ok(None),
                    Ok(Piece::One(c)) => out.reversed = Some(c),
                    Ok(Piece::None) => {}
                }
            }
        }
        Ok(Some(out))
    }

    fn one_curve(&self, t: &HCurve, first: f64, last: f64) -> Result<Piece<HCurve>> {
        let order = match t.continuity() {
            Continuity::C3 | Continuity::CN => Continuity::C2,
            c => c,
        };
        let approx = ApproxCurve3d::new(&CurveAdaptor::Geom(GeomAdaptorCurve::new(t)?), self.precision, order, 1, 9)?;
        let (true, Some(c)) = (approx.is_done(), approx.curve()) else { return Ok(Piece::None) };
        let mut split = self.split3d.borrow_mut();
        split.init(&Arc::new(Curve::BSpline(c.clone())), first, last);
        split.perform(true)?;
        Ok(if split.status(Status::Fail) { Piece::None } else { Piece::of(split.curves()) })
    }

    /// `refuses` says whether the status makes the whole fail when the tool has it, or when it has it not.
    fn one_curve2d(&self, approx: &ApproxCurve2dConvert, first: f64, last: f64, status: Status, refuses: bool) -> Result<Piece<HCurve2d>> {
        let (true, Some(c)) = (approx.is_done(), approx.curve()) else { return Ok(Piece::None) };
        let mut split = self.split2d.borrow_mut();
        split.init(&Arc::new(Curve2d::BSpline(c.clone())), first, last);
        split.perform(true)?;
        Ok(if split.status(status) == refuses { Piece::Several } else { Piece::of(split.curves()) })
    }
}

/// What the approximation gave.
enum Piece<T> {
    None,
    One(T),
    /// More than one curve, or a tool that failed: nothing is joined.
    Several,
}

impl<T: Clone> Piece<T> {
    fn of(curves: &[T]) -> Self {
        match curves {
            [c, ..] if curves.len() == 1 => Piece::One(c.clone()),
            _ => Piece::Several,
        }
    }
}

fn inside(first: f64, last: f64, f: f64, l: f64) -> (f64, f64) {
    (if first < f { f } else { first }, if last > l { l } else { last })
}
