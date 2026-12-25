// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! ShapeUpgrade_EdgeDivide and ShapeUpgrade_ClosedEdgeDivide: where an edge is to be cut.

use std::cell::RefCell;
use std::rc::Rc;

use occt_shapeanalysis::prelude::*;
use occt_shapeanalysis::shape_analysis::ShapeAnalysisEdge;

use crate::split_curve::{Split2d, Split3d, SplitCurve2d, SplitCurve3d};
use crate::tool::ShapeUpgradeTool;
use crate::Result;

/// The tools for the curves are shared by the ones for edges, for wires and for small curves.
pub type HSplitCurve3d = Rc<RefCell<SplitCurve3d>>;
pub type HSplitCurve2d = Rc<RefCell<SplitCurve2d>>;

pub fn split_curve3d(kind: Split3d) -> HSplitCurve3d {
    Rc::new(RefCell::new(SplitCurve3d::new(kind)))
}

pub fn split_curve2d(kind: Split2d) -> HSplitCurve2d {
    Rc::new(RefCell::new(SplitCurve2d::new(kind)))
}

pub struct EdgeDivide {
    /// ShapeUpgrade_ClosedEdgeDivide: a closed edge is cut at the point farthest from its vertex.
    pub closed: bool,
    pub tool: ShapeUpgradeTool,
    pub face: Face,
    pub split3d: HSplitCurve3d,
    pub split2d: HSplitCurve2d,
    pub has_curve3d: bool,
    pub has_curve2d: bool,
    pub knots3d: Vec<f64>,
    pub knots2d: Vec<f64>,
}

impl EdgeDivide {
    pub fn new(closed: bool) -> Self {
        EdgeDivide {
            closed,
            tool: ShapeUpgradeTool::default(),
            face: Face::default(),
            split3d: split_curve3d(Split3d::Plain),
            split2d: split_curve2d(Split2d::Plain),
            has_curve3d: false,
            has_curve2d: false,
            knots3d: vec![],
            knots2d: vec![],
        }
    }

    /// Compute: the values for the curve in space and for the one in the parameters. True when the edge is to be cut.
    pub fn compute(&mut self, e: &Edge) -> Result<bool> {
        self.knots3d.clear();
        self.knots2d.clear();
        (self.has_curve3d, self.has_curve2d) = (false, false);
        let sae = ShapeAnalysisEdge::new();
        if self.closed {
            let (v1, v2) = (sae.first_vertex(e), sae.last_vertex(e));
            if !v1.is_same(&v2) || bt::degenerated(e) {
                return Ok(false);
            }
            return self.compute_closed(e, &v1);
        }
        let (c3, f, l) = curve3d(e);
        self.has_curve3d = c3.is_some();
        if let Some(c) = c3 {
            let mut t = self.split3d.borrow_mut();
            t.init(&c, f, l);
            t.compute()?;
            self.knots3d = t.split_values().to_vec();
        }
        let (c2, f, l) = if self.face.is_null() { (None, 0., 0.) } else { sae.pcurve_face(e, &self.face, false) };
        self.has_curve2d = c2.is_some();
        if let Some(c) = c2 {
            let mut t = self.split2d.borrow_mut();
            t.init(&c, f, l);
            t.compute()?;
            self.knots2d = t.split_values().to_vec();
        }
        // Without a curve the tool still has the status of the edge before.
        Ok(self.split3d.borrow().status(Status::Done) || self.split2d.borrow().status(Status::Done))
    }

    fn compute_closed(&mut self, e: &Edge, v: &Vertex) -> Result<bool> {
        let p = bt::pnt(v);
        let tol = self.tool.limit_tolerance(bt::tolerance_vertex(v));
        let (c3, f, l) = curve3d(e);
        self.has_curve3d = c3.is_some();
        let (c2, f2, l2) = if self.face.is_null() { (None, 0., 0.) } else { ShapeAnalysisEdge::new().pcurve_face(e, &self.face, false) };
        self.has_curve2d = c2.is_some();
        if let Some(c) = c3 {
            let Some(par) = farthest(&p, tol * tol, f, l, |t| Ok(c.value(t)?))? else { return Ok(false) };
            let mut t = self.split3d.borrow_mut();
            t.init(&c, f, l);
            t.set_split_values(&[par]);
            self.knots3d = t.split_values().to_vec();
            if let Some(c) = c2 {
                let mut t = self.split2d.borrow_mut();
                t.init(&c, f2, l2);
                self.knots2d = t.split_values().to_vec();
            }
            return Ok(true);
        }
        if let (Some(c), Some(s)) = (c2, surface_of(&self.face)) {
            let at = |t: f64| {
                let q = c.value(t)?;
                Ok(s.value(q.x(), q.y())?)
            };
            let Some(par) = farthest(&p, tol * tol, f2, l2, at)? else { return Ok(false) };
            let mut t = self.split2d.borrow_mut();
            t.init(&c, f2, l2);
            t.set_split_values(&[par]);
            self.knots2d = t.split_values().to_vec();
            return Ok(true);
        }
        Ok(false)
    }
}

/// Of 22 points of a curve the parameter of the one farthest from `p`, when it is farther than the tolerance.
fn farthest(p: &Pnt, tol2: f64, f: f64, l: f64, at: impl Fn(f64) -> Result<Pnt>) -> Result<Option<f64>> {
    let step = (l - f) / 22.;
    let (mut best, mut d_max, mut t) = (f, 0., f + step);
    for _ in 1..23 {
        let d = p.square_distance(&at(t)?);
        if d > d_max {
            best = t;
            d_max = d;
        }
        t += step;
    }
    Ok((d_max > tol2).then_some(best))
}
