// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! ShapeFix_Shape: repairs any shape with the tool for its kind.

use occt_shapeanalysis::prelude::*;
use occt_shapeanalysis::shape_analysis::ShapeAnalysisEdge;

use crate::edge::ShapeFixEdge;
use crate::face::ShapeFixFace;
use crate::root::ShapeFixRoot;
use crate::shapefix;
use crate::shell::ShapeFixShell;
use crate::solid::ShapeFixSolid;
use crate::wire::ShapeFixWire;
use crate::Result;

/// The modes: -1 leaves the choice to the tool, 0 never, 1 always.
#[derive(Clone, Debug)]
pub struct ShapeModes {
    pub fix_solid: i32,
    pub fix_free_shell: i32,
    pub fix_free_face: i32,
    pub fix_free_wire: i32,
    pub fix_same_parameter: i32,
    pub fix_vertex_position: i32,
    pub fix_vertex_tol: i32,
}

pub struct ShapeFixShape {
    pub root: ShapeFixRoot,
    pub modes: ShapeModes,
    shape: Shape,
    result: Shape,
    fix_solid: ShapeFixSolid,
    /// Shapes that were worked on already, without their location.
    fixing: MapOfShape,
    status: i32,
}

impl Default for ShapeFixShape {
    fn default() -> Self {
        ShapeFixShape {
            root: ShapeFixRoot::new(),
            modes: ShapeModes {
                fix_solid: -1,
                fix_free_shell: -1,
                fix_free_face: -1,
                fix_free_wire: -1,
                fix_same_parameter: -1,
                fix_vertex_position: 0,
                fix_vertex_tol: -1,
            },
            shape: Shape::default(),
            result: Shape::default(),
            fix_solid: ShapeFixSolid::new(),
            fixing: MapOfShape::new(),
            status: encode_status(Status::Ok),
        }
    }
}

impl ShapeFixShape {
    pub fn new() -> Self {
        Self::default()
    }
    pub fn from_shape(shape: &Shape) -> Self {
        let mut s = Self::new();
        s.init(shape);
        s
    }
    pub fn init(&mut self, shape: &Shape) {
        self.shape = shape.clone();
        self.context_or_new();
        self.result = shape.clone();
    }
    fn context_or_new(&mut self) -> HReShape {
        if let Some(c) = self.root.context() {
            return c.clone();
        }
        let c = HReShape::new();
        c.set_mode_consider_location(true);
        self.root.set_context(Some(c.clone()));
        c
    }
    /// SetMsgRegistrator: what all the tools of the shape do is told there.
    pub fn set_messages(&mut self, m: Option<HMessages>) {
        self.root.messages = m.clone();
        self.fix_solid.set_messages(m);
    }
    pub fn set_context(&mut self, context: Option<HReShape>) {
        self.root.set_context(context);
    }
    pub fn context(&self) -> Option<HReShape> {
        self.root.context().cloned()
    }
    pub fn set_precision(&mut self, preci: f64) {
        self.root.set_precision(preci);
        self.fix_solid.set_precision(preci);
    }
    pub fn set_min_tolerance(&mut self, mintol: f64) {
        self.root.set_min_tolerance(mintol);
        self.fix_solid.set_min_tolerance(mintol);
    }
    pub fn set_max_tolerance(&mut self, maxtol: f64) {
        self.root.set_max_tolerance(maxtol);
        self.fix_solid.set_max_tolerance(maxtol);
    }
    pub fn fix_solid_tool(&mut self) -> &mut ShapeFixSolid {
        &mut self.fix_solid
    }
    pub fn fix_shell_tool(&mut self) -> &mut ShapeFixShell {
        self.fix_solid.fix_shell_tool()
    }
    pub fn fix_face_tool(&mut self) -> &mut ShapeFixFace {
        self.fix_shell_tool().fix_face_tool()
    }
    pub fn fix_wire_tool(&mut self) -> &mut ShapeFixWire {
        self.fix_face_tool().fix_wire_tool()
    }
    pub fn fix_edge_tool(&mut self) -> &mut ShapeFixEdge {
        self.fix_wire_tool().fix_edge_tool()
    }
    /// Shape: the result.
    pub fn shape(&self) -> Shape {
        self.result.clone()
    }
    pub fn status(&self, s: Status) -> bool {
        decode_status(self.status, s)
    }

    pub fn perform(&mut self) -> Result<bool> {
        let ctx = self.context_or_new();
        if self.shape.is_null() {
            return Ok(false);
        }
        let need = |mode: i32| ShapeFixRoot::need_fix(mode, true);
        let sav_vertex_tol = self.modes.fix_vertex_tol;
        let sav_small_area_wire = self.fix_face_tool().modes.fix_small_area_wire;
        if sav_small_area_wire == -1 && self.shape.shape_type() == ShapeEnum::Face {
            self.fix_face_tool().modes.fix_small_area_wire = 1;
        }
        self.status = encode_status(Status::Ok);
        let mut status = false;

        // A shape that is there several times is repaired once.
        let null_loc = self.shape.located(Location::default());
        if ctx.is_new_shape(&self.shape) || self.fixing.contains(&null_loc) {
            self.result = ctx.apply(&self.shape);
            return Ok(true);
        }
        self.fixing.add(&null_loc);

        let mut s = ctx.apply(&self.shape);
        if need(self.modes.fix_vertex_position) {
            shapefix::fix_vertex_position(&mut s, self.root.precision(), &ctx)?;
        }
        if s.is_null() {
            self.result = s;
            self.fix_face_tool().modes.fix_small_area_wire = sav_small_area_wire;
            return Ok(false);
        }
        match s.shape_type() {
            ShapeEnum::Compound | ShapeEnum::CompSolid => {
                let shape = self.shape.clone();
                let sav_same_parameter = self.modes.fix_same_parameter;
                self.modes.fix_same_parameter = 0;
                self.modes.fix_vertex_tol = 0;
                for x in TIter::new(&s, true, true) {
                    self.shape = x;
                    if self.perform()? {
                        status = true;
                    }
                }
                self.modes.fix_same_parameter = sav_same_parameter;
                self.modes.fix_vertex_tol = sav_vertex_tol;
                self.shape = shape;
            }
            ShapeEnum::Solid if need(self.modes.fix_solid) => {
                self.fix_solid.init(&as_solid(&s));
                self.fix_solid.set_context(Some(ctx.clone()));
                status = self.fix_solid.perform()?;
                self.status |= encode_status(Status::Done4);
            }
            ShapeEnum::Shell if need(self.modes.fix_free_shell) => {
                let sfsh = self.fix_shell_tool();
                sfsh.init(&as_shell(&s));
                sfsh.set_context(Some(ctx.clone()));
                status = sfsh.perform()?;
                self.status |= encode_status(Status::Done4);
            }
            ShapeEnum::Face if need(self.modes.fix_free_face) => {
                let sff = self.fix_face_tool();
                let sav_topo = sff.fix_wire_tool().modes.modify_topology;
                sff.fix_wire_tool().modes.modify_topology = true;
                sff.init(&as_f(&s))?;
                sff.set_context(Some(ctx.clone()));
                status = sff.perform()?;
                sff.fix_wire_tool().modes.modify_topology = sav_topo;
                self.status |= encode_status(Status::Done3);
            }
            ShapeEnum::Wire if need(self.modes.fix_free_wire) => {
                let sfw = self.fix_wire_tool();
                let sav_topo = sfw.modes.modify_topology;
                let sav_closed = sfw.modes.closed_wire;
                sfw.modes.modify_topology = true;
                if !s.closed() {
                    sfw.modes.closed_wire = false;
                }
                sfw.set_face(&Face::default())?;
                sfw.load(&as_w(&s));
                sfw.set_context(Some(ctx.clone()));
                if sfw.perform()? {
                    status = true;
                    ctx.replace(&s, &sfw.wire());
                }
                sfw.modes.modify_topology = sav_topo;
                sfw.modes.closed_wire = sav_closed;
                self.status |= encode_status(Status::Done2);
            }
            ShapeEnum::Edge => {
                let sfe = self.fix_edge_tool();
                sfe.set_context(Some(ctx.clone()));
                if sfe.fix_vertex_tolerance(&as_e(&s))? {
                    self.status |= encode_status(Status::Done1);
                }
            }
            _ => {}
        }

        self.result = ctx.apply(&s);
        if need(self.modes.fix_same_parameter) {
            self.fix_faces_without_pcurves(&s, &ctx)?;
            shapefix::same_parameter(&self.result, false, 0., None)?;
        }
        if need(self.modes.fix_vertex_tol) {
            let faces: Vec<Shape> = Explorer::find(&self.result, ShapeEnum::Face).collect();
            if faces.len() > 1 {
                let sfe = self.fix_edge_tool();
                for f in &faces {
                    for e in Explorer::find(f, ShapeEnum::Edge) {
                        sfe.fix_vertex_tolerance_face(&as_e(&e), &as_f(f))?;
                    }
                }
            }
        }
        self.result = ctx.apply(&self.result);
        self.fix_face_tool().modes.fix_small_area_wire = sav_small_area_wire;
        Ok(status)
    }

    /// Where wires cross or touch on a face, their edges are cut, also in the faces on the other side. Those that were worked
    /// on before have pieces without a curve on their surface then, and are worked on once more. OCCT leaves them so.
    fn fix_faces_without_pcurves(&mut self, before: &Shape, ctx: &HReShape) -> Result<()> {
        let mut faces: Vec<Shape> = Explorer::find(&self.result, ShapeEnum::Face).filter(|f| edges_without_pcurve(&as_f(f)).next().is_some()).collect();
        if !faces.is_empty() {
            let mut given = MapOfShape::new();
            Explorer::find(before, ShapeEnum::Edge).for_each(|e| {
                given.add(&e);
            });
            faces.retain(|f| edges_without_pcurve(&as_f(f)).any(|e| !given.contains(&e)));
        }
        for face in &faces {
            let sff = self.fix_face_tool();
            sff.init(&as_f(face))?;
            sff.set_context(Some(ctx.clone()));
            sff.perform()?;
        }
        if !faces.is_empty() {
            self.result = ctx.apply(&self.result);
        }
        Ok(())
    }
}

fn edges_without_pcurve(face: &Face) -> impl Iterator<Item = Shape> + '_ {
    let is_plane = surface_of(face).is_none_or(|s| matches!(&*s, Surface::Plane(_)));
    let has_none = move |e: &Shape| !bt::degenerated(&as_e(e)) && !ShapeAnalysisEdge::new().has_pcurve_face(&as_e(e), face);
    Explorer::find(face, ShapeEnum::Edge).filter(move |e| !is_plane && has_none(e))
}
