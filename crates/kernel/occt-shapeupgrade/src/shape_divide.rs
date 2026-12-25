// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! ShapeUpgrade_ShapeDivide and its subclasses: the tools that cut the faces, wires and edges of a whole shape.
//! ShapeUpgrade_ShapeConvertToBezier has its own file.

use std::sync::Arc;

use occt_geom::Shape as Continuity;
use occt_shapeanalysis::prelude::*;

use crate::edge_divide::{split_curve2d, split_curve3d, EdgeDivide};
use crate::face_divide::{AreaOptions, FaceDivide, FaceDivideKind};
use crate::shape_convert_to_bezier::BezierModes;
use crate::split_curve::{Split2d, Split3d};
use crate::split_surface::{SplitSurface, SplitSurfaceKind};
use crate::wire_divide::WireDivide;
use crate::Result;

/// The surfaces on which two faces of a shape lie side by side, with one pcurve for both at their common edge.
fn surfaces_with_neighbours(s: &Shape) -> Vec<(HSurface, Location)> {
    let mut faces_of = IndexedDataMapOfShape::new();
    top_exp::map_shapes_and_unique_ancestors(s, ShapeEnum::Edge, ShapeEnum::Face, &mut faces_of, false);
    let mut shared: Vec<(HSurface, Location)> = Vec::new();
    for (e, faces) in faces_of.iter() {
        for (i, f) in faces.iter().enumerate() {
            let (Some(s), l) = bt::surface(&as_f(f)) else { continue };
            let same = |g: &Shape| matches!(bt::surface(&as_f(g)), (Some(t), k) if Arc::ptr_eq(&s, &t) && l == k);
            if faces[..i].iter().any(same) && !bt::is_closed_on_face(&as_e(e), &as_f(f)) && !shared.iter().any(|(t, k)| Arc::ptr_eq(&s, t) && l == *k) {
                shared.push((s, l));
            }
        }
    }
    shared
}

/// What ShapeUpgrade_ShapeDivideContinuity asks for.
#[derive(Clone, Copy, Debug)]
pub struct ContinuityOptions {
    pub curve3d: Continuity,
    pub curve2d: Continuity,
    pub surface: Continuity,
    pub tolerance3d: f64,
    pub tolerance2d: f64,
}

impl Default for ContinuityOptions {
    fn default() -> Self {
        ContinuityOptions { curve3d: Continuity::C1, curve2d: Continuity::C1, surface: Continuity::C1, tolerance3d: CONFUSION, tolerance2d: P_CONFUSION }
    }
}

/// Where the tool for the faces comes from (GetSplitFaceTool).
pub enum DivideKind {
    /// One tool for the whole life of the ShapeDivide.
    Given(Box<FaceDivide>),
    /// ShapeUpgrade_ShapeDivideArea.
    Area(AreaOptions),
    /// ShapeUpgrade_ShapeDivideContinuity.
    Continuity(ContinuityOptions),
    /// ShapeUpgrade_ShapeConvertToBezier.
    Bezier(BezierModes),
}

pub struct ShapeDivide {
    pub kind: DivideKind,
    pub precision: f64,
    pub min_tol: f64,
    pub max_tol: f64,
    /// Splines are cut with Segment rather than trimmed.
    pub segment_mode: bool,
    pub edge_mode: i32,
    pub messages: Option<HMessages>,
    pub(crate) context: HReShape,
    pub(crate) shape: Shape,
    pub(crate) result: Shape,
    status: i32,
    /// How deep the conversion to Bezier is in itself; only the outermost call does the rest of the work.
    pub(crate) level: i32,
}

impl ShapeDivide {
    pub fn new(s: &Shape, kind: DivideKind) -> Self {
        ShapeDivide {
            kind,
            precision: CONFUSION,
            min_tol: CONFUSION,
            max_tol: 1.,
            segment_mode: true,
            edge_mode: 2,
            messages: None,
            context: HReShape::new(),
            shape: s.clone(),
            result: Shape::default(),
            status: 0,
            level: 0,
        }
    }

    /// ShapeUpgrade_ShapeDivide with the tool for the faces it is made with, which cuts nothing by itself.
    pub fn plain(s: &Shape) -> Self {
        Self::new(s, DivideKind::Given(Box::new(FaceDivide::new(FaceDivideKind::Plain))))
    }

    /// ShapeUpgrade_ShapeDivideAngle.
    pub fn angle(s: &Shape, max_angle: f64) -> Self {
        let mut tool = FaceDivide::new(FaceDivideKind::Plain);
        tool.split_surface = Some(SplitSurface::new(SplitSurfaceKind::Angle(max_angle)));
        tool.wire_divide = None;
        Self::new(s, DivideKind::Given(Box::new(tool)))
    }

    /// ShapeUpgrade_ShapeDivideArea.
    pub fn area(s: &Shape, options: AreaOptions) -> Self {
        Self::new(s, DivideKind::Area(options))
    }

    /// ShapeUpgrade_ShapeDivideClosed.
    pub fn closed(s: &Shape, nb_split_points: i32) -> Self {
        let mut tool = FaceDivide::new(FaceDivideKind::Closed(nb_split_points.max(1)));
        tool.wire_divide = None;
        Self::new(s, DivideKind::Given(Box::new(tool)))
    }

    /// ShapeUpgrade_ShapeDivideClosedEdges. (The number of points OCCT takes here it does not use.)
    pub fn closed_edges(s: &Shape) -> Self {
        let mut tool = FaceDivide::new(FaceDivideKind::Plain);
        tool.wire_divide = Some(WireDivide { edge_divide: EdgeDivide::new(true), ..WireDivide::default() });
        tool.split_surface = None;
        Self::new(s, DivideKind::Given(Box::new(tool)))
    }

    /// ShapeUpgrade_ShapeDivideContinuity.
    pub fn continuity(s: &Shape, options: ContinuityOptions) -> Self {
        Self::new(s, DivideKind::Continuity(options))
    }

    pub fn context(&self) -> &HReShape {
        &self.context
    }

    pub fn set_context(&mut self, ctx: HReShape) {
        self.context = ctx;
    }

    pub fn result(&self) -> &Shape {
        &self.result
    }

    pub fn status(&self, s: Status) -> bool {
        decode_status(self.status, s)
    }

    fn add_status(&mut self, s: Status) {
        self.status |= encode_status(s);
    }

    /// GetSplitFaceTool: the tool that is there, or a new one.
    fn take_tool(&mut self) -> Box<FaceDivide> {
        let mut tool = FaceDivide::new(FaceDivideKind::Plain);
        match &mut self.kind {
            DivideKind::Given(t) => std::mem::swap(&mut **t, &mut tool),
            DivideKind::Area(o) => tool = FaceDivide::new(FaceDivideKind::Area(*o)),
            DivideKind::Continuity(o) => {
                tool.split_surface = Some(SplitSurface::new(SplitSurfaceKind::Continuity { criterion: o.surface, tolerance: o.tolerance3d }));
                tool.wire_divide = Some(WireDivide {
                    split3d: split_curve3d(Split3d::Continuity { criterion: o.curve3d, tolerance: o.tolerance3d }),
                    split2d: split_curve2d(Split2d::Continuity { criterion: o.curve2d, tolerance: o.tolerance2d }),
                    ..WireDivide::default()
                });
            }
            DivideKind::Bezier(o) => tool = o.face_tool(self.edge_mode),
        }
        Box::new(tool)
    }

    /// Perform; the class for Bezier surfaces has another one.
    pub fn perform(&mut self, new_context: bool) -> Result<bool> {
        if let DivideKind::Bezier(modes) = self.kind {
            return self.perform_bezier(new_context, modes);
        }
        self.divide(new_context)
    }

    pub(crate) fn divide(&mut self, new_context: bool) -> Result<bool> {
        self.status = encode_status(Status::Ok);
        if self.shape.is_null() {
            self.add_status(Status::Fail1);
            return Ok(false);
        }
        if new_context {
            self.context = HReShape::new();
        }
        if self.shape.shape_type() == ShapeEnum::Compound {
            return self.divide_compound();
        }
        let mut tool = self.take_tool();
        let r = self.divide_faces(&mut tool);
        let r = r.and_then(|()| self.divide_wires(&mut tool));
        if let DivideKind::Given(t) = &mut self.kind {
            *t = tool;
        }
        r?;
        self.result = self.context.apply(&self.shape);
        Ok(!self.result.is_same(&self.shape))
    }

    fn divide_compound(&mut self) -> Result<bool> {
        let mut status = self.status;
        let c = Builder.make_compound();
        let whole = self.shape.clone();
        for mut child in TIter::new(&whole, false, true) {
            let loc = child.location().clone();
            let consider = self.context.mode_consider_location();
            if consider {
                child.set_location(Location::default());
            }
            self.shape = self.context.apply(&child);
            self.perform(false)?;
            if consider {
                self.result.set_location(loc);
            }
            self.result.set_orientation(self.result.orientation().compose(whole.orientation()));
            Builder.add(&c, &self.result)?;
            status |= self.status;
        }
        self.shape = whole;
        self.status = status;
        if self.status(Status::Done) {
            self.result = self.context.apply(&c);
            self.context.replace(&self.shape, &self.result);
            return Ok(true);
        }
        self.result = self.shape.clone();
        Ok(false)
    }

    fn tell(&self, s: &Shape, divided: &'static str, converted: &'static str) {
        if let Some(m) = &self.messages {
            m.send(s, if matches!(self.kind, DivideKind::Bezier(_)) { converted } else { divided });
        }
    }

    fn divide_faces(&mut self, tool: &mut FaceDivide) -> Result<()> {
        tool.tool.set_precision(self.precision);
        tool.tool.set_max_tolerance(self.max_tol);
        tool.segment_mode = self.segment_mode;
        tool.shared = surfaces_with_neighbours(&self.shape);
        if let Some(w) = &mut tool.wire_divide {
            w.tool.set_min_tolerance(self.min_tol);
            w.edge_mode = self.edge_mode;
        }
        for f in Explorer::find(&self.shape, ShapeEnum::Face) {
            let s = self.context.apply(&f.oriented(Orientation::Forward));
            for x in Explorer::find(&s, ShapeEnum::Face) {
                tool.init(&as_f(&x));
                tool.tool.set_context(self.context.clone());
                // OCCT catches what is thrown for a face and goes on with the next one.
                if tool.perform().is_err() {
                    self.add_status(Status::Fail2);
                    continue;
                }
                if tool.status(Status::Fail) {
                    self.add_status(Status::Fail2);
                }
                if tool.status(Status::Done) {
                    self.context.replace(&x, tool.result());
                    self.tell(&x, "ShapeDivide.FaceDivide.MSG0", "ShapeDivide.FaceConvertToBezier.MSG0");
                    for s in [Status::Done1, Status::Done2] {
                        if tool.status(s) {
                            self.add_status(s);
                        }
                    }
                }
            }
        }
        Ok(())
    }

    /// The wires outside of faces, and the edges outside of wires.
    fn divide_wires(&mut self, tool: &mut FaceDivide) -> Result<()> {
        let Some(split) = &mut tool.wire_divide else { return Ok(()) };
        split.face = Face::default();
        split.tool.set_precision(self.precision);
        split.tool.set_max_tolerance(self.max_tol);
        split.tool.set_min_tolerance(self.min_tol);
        split.edge_mode = self.edge_mode;
        for (kind, outside) in [(ShapeEnum::Wire, ShapeEnum::Face), (ShapeEnum::Edge, ShapeEnum::Wire)] {
            for x in Explorer::new(&self.shape, kind, outside) {
                let x = x.oriented(Orientation::Forward);
                if kind == ShapeEnum::Edge {
                    let (v2, v1) = top_exp::vertices(&as_e(&x), false);
                    if v1.is_null() && v2.is_null() {
                        continue;
                    }
                }
                for y in Explorer::find(&self.context.apply(&x), kind) {
                    if kind == ShapeEnum::Edge {
                        split.load_edge(&as_e(&y))?;
                    } else {
                        split.load_wire(&as_w(&y));
                    }
                    split.tool.set_context(self.context.clone());
                    split.perform()?;
                    if split.status(Status::Fail) {
                        self.status |= encode_status(Status::Fail3);
                    }
                    if split.status(Status::Done) {
                        self.context.replace(&y, &split.wire);
                        if kind == ShapeEnum::Edge {
                            self.tell(&y, "ShapeDivide.EdgeDivide.MSG0", "ShapeDivide.EdgeConvertToBezier.MSG0");
                        } else {
                            self.tell(&y, "ShapeDivide.WireDivide.MSG0", "ShapeDivide.WireConvertToBezier.MSG0");
                        }
                        self.status |= encode_status(Status::Done1);
                    }
                }
            }
        }
        Ok(())
    }
}
