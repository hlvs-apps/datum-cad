// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! ShapeUpgrade_ShapeConvertToBezier.

use std::sync::Arc;

use occt_geom::geom2d::BezierCurve2d;
use occt_shapeanalysis::prelude::*;
use occt_shapeanalysis::shape_analysis::ShapeAnalysisEdge;
use occt_approx2::geomlib::same_range;
use occt_shapefix::edge::replace_shared_pcurve;
use occt_shapefix::ShapeFixWire;

use crate::edge_divide::{split_curve2d, split_curve3d};
use crate::face_divide::{FaceDivide, FaceDivideKind};
use crate::shape_divide::{DivideKind, ShapeDivide};
use crate::split_curve::{Split2d, Split3d};
use crate::split_surface::{SplitSurface, SplitSurfaceKind};
use crate::wire_divide::WireDivide;
use crate::Result;

/// What is converted. OCCT begins with the first three switched off and the others on.
#[derive(Clone, Copy, Debug)]
pub struct BezierModes {
    pub mode_2d: bool,
    pub mode_3d: bool,
    pub mode_surface: bool,
    pub line_3d: bool,
    pub circle_3d: bool,
    pub conic_3d: bool,
    pub plane: bool,
    pub revolution: bool,
    pub extrusion: bool,
    pub bspline: bool,
}

impl Default for BezierModes {
    fn default() -> Self {
        BezierModes {
            mode_2d: false,
            mode_3d: false,
            mode_surface: false,
            line_3d: true,
            circle_3d: true,
            conic_3d: true,
            plane: true,
            revolution: true,
            extrusion: true,
            bspline: true,
        }
    }
}

impl BezierModes {
    /// GetSplitFaceTool.
    pub(crate) fn face_tool(&self, edge_mode: i32) -> FaceDivide {
        let mut tool = FaceDivide::new(FaceDivideKind::Plain);
        let mut w = WireDivide { edge_mode, small_bezier: true, ..WireDivide::default() };
        if self.mode_3d {
            w.split3d = split_curve3d(Split3d::Bezier { line_mode: self.line_3d, circle_mode: self.circle_3d, conic_mode: self.conic_3d });
        }
        if self.mode_2d {
            w.split2d = split_curve2d(Split2d::Bezier);
        }
        tool.wire_divide = Some(w);
        if self.mode_surface {
            tool.split_surface = Some(SplitSurface::new(SplitSurfaceKind::Bezier {
                plane_mode: self.plane,
                revolution_mode: self.revolution,
                extrusion_mode: self.extrusion,
                bspline_mode: self.bspline,
            }));
        }
        tool
    }
}

impl ShapeDivide {
    /// ShapeUpgrade_ShapeConvertToBezier.
    pub fn to_bezier(s: &Shape, modes: BezierModes) -> Self {
        Self::new(s, DivideKind::Bezier(modes))
    }

    /// Perform: first the surfaces, then the curves, at last the ends of neighbouring curves are joined.
    pub(crate) fn perform_bezier(&mut self, new_context: bool, modes: BezierModes) -> Result<bool> {
        self.level += 1;
        let r = if self.level == 1 { self.convert(new_context, modes) } else { self.divide(new_context) };
        self.kind = DivideKind::Bezier(modes);
        self.level -= 1;
        r
    }

    fn convert(&mut self, mut new_context: bool, m: BezierModes) -> Result<bool> {
        let mut res = false;
        if m.mode_surface {
            self.kind = DivideKind::Bezier(BezierModes { mode_2d: false, mode_3d: false, ..m });
            res = self.divide(new_context)?;
            new_context = false;
            self.shape = self.result.clone();
        }
        if m.mode_2d || m.mode_3d {
            self.kind = DivideKind::Bezier(BezierModes { mode_surface: false, ..m });
            res = self.divide(new_context)?;
        }
        for f in Explorer::find(&self.result, ShapeEnum::Face) {
            let face = as_f(&f.oriented(Orientation::Forward));
            for w in Explorer::find(&face, ShapeEnum::Wire) {
                let mut sfw = ShapeFixWire::from_wire_face(&as_w(&w), &face, self.precision)?;
                sfw.fix_reorder(false)?;
                sfw.fix_shifted()?;
                let wd = sfw.wire_data().clone();
                let n = wd.nb_edges();
                for i in 1..=n {
                    let e = wd.edge(i);
                    straighten_curve3d(&e, m.mode_2d)?;
                    join_pcurves(&e, &wd.edge(if i == n { 1 } else { i + 1 }), &face)?;
                }
            }
        }
        Ok(res)
    }
}

/// The Bezier curve of an edge runs over the whole range from 0 to 1, from vertex to vertex.
fn straighten_curve3d(e: &Edge, mode_2d: bool) -> Result<()> {
    let (Some(c), first, last) = ShapeAnalysisEdge::new().curve3d(e, false) else { return Ok(()) };
    let Curve::Bezier(b) = &*c else {
        if mode_2d {
            Builder.same_range(e, true)?;
        }
        return Ok(());
    };
    let mut b = b.clone();
    let (v1, v2) = top_exp::vertices(e, false);
    if first != 0. || last != 1. {
        if first > P_CONFUSION || last < 1. - P_CONFUSION {
            b.segment(first, last)?;
        }
        ShapeBuildEdge::new().set_range_3d(e, 0., 1.);
    }
    let (p1, p2) = (b.d0(first)?, b.d0(last)?);
    let (q1, q2) = (point_of(&v1)?, point_of(&v2)?);
    if p1.distance(&q1) > CONFUSION {
        b.set_pole(1, q1)?;
    }
    if p2.distance(&q2) > CONFUSION {
        b.set_pole(b.nb_poles(), q2)?;
    }
    Builder.update_edge_curve(e, Some(Arc::new(Curve::Bezier(b))), &Location::default(), 0.)?;
    Ok(())
}

/// The Bezier curve of an edge on a face, with its range.
fn bezier_of(e: &Edge, f: &Face) -> Option<(HCurve2d, BezierCurve2d, f64, f64)> {
    let (c, first, last) = ShapeAnalysisEdge::new().pcurve_face(e, f, false);
    let c = c?;
    let Curve2d::Bezier(b) = &*c else { return None };
    let b = b.clone();
    Some((c, b, first, last))
}

/// Changes the Bezier curve that an edge has on a face. Where it is not one, nothing happens.
fn change(e: &Edge, f: &Face, how: impl FnOnce(&mut BezierCurve2d) -> occt_geom::Result<()>) -> Result<()> {
    if let Some((old, mut b, ..)) = bezier_of(e, f) {
        how(&mut b)?;
        replace_shared_pcurve(e, &old, &Arc::new(Curve2d::Bezier(b)));
    }
    Ok(())
}

/// The curve of `e` over the range from 0 to 1. `seam` and `forward` are those of the edge the walk is at.
fn whole_range(e: &Edge, f: &Face, seam: bool, forward: bool) -> Result<bool> {
    let Some((_, _, first, last)) = bezier_of(e, f) else { return Ok(false) };
    if first == 0. && last == 1. {
        return Ok(true);
    }
    if first > P_CONFUSION || last < 1. - P_CONFUSION {
        change(e, f, |b| b.segment(first, last))?;
        if seam {
            let sae = ShapeAnalysisEdge::new();
            let back = as_e(&e.as_shape().reversed());
            change(&back, f, |b| b.segment(first, last))?;
            let new = sae.pcurve_face(e, f, false).0;
            let mut rev = sae.pcurve_face(&back, f, false).0;
            if let Some(c) = rev.as_ref().filter(|c| !matches!(&***c, Curve2d::Bezier(_))) {
                rev = same_range(P_CONFUSION, c, first, last, 0., 1.)?;
            }
            let (a, b) = if forward { (new, rev) } else { (rev, new) };
            Builder.update_edge_pcurves_face(e, a, b, f, 0.)?;
        }
    }
    Builder.range_face(e, f, 0., 1.)?;
    Ok(true)
}

/// The curves of two edges that follow each other on a face meet in one point.
fn join_pcurves(e: &Edge, next: &Edge, f: &Face) -> Result<()> {
    let forward = e.orientation() == Orientation::Forward;
    let seam = bt::is_closed_on_face(e, f);
    if !whole_range(e, f, seam, forward)? || !whole_range(next, f, seam, forward)? {
        return Ok(());
    }
    let (Some((_, b, ..)), Some((_, n, ..))) = (bezier_of(e, f), bezier_of(next, f)) else { return Ok(()) };
    let at_end = match e.orientation() {
        Orientation::Forward => true,
        Orientation::Reversed => false,
        _ => return Ok(()),
    };
    let at_start = match next.orientation() {
        Orientation::Forward => true,
        Orientation::Reversed => false,
        _ => return Ok(()),
    };
    let p = b.d0(if at_end { b.last_parameter() } else { b.first_parameter() })?;
    let q = n.d0(if at_start { n.first_parameter() } else { n.last_parameter() })?;
    if p.distance(&q) > P_CONFUSION {
        let mid = Pnt2d::from_xy(p.xy().added(q.xy()).multiplied(0.5));
        change(e, f, |b| b.set_pole(if at_end { b.nb_poles() } else { 1 }, mid))?;
        change(next, f, |b| b.set_pole(if at_start { 1 } else { b.nb_poles() }, mid))?;
    }
    Ok(())
}
