// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! ShapeUpgrade_UnifySameDomain: joins neighbouring faces that lie on one surface, and edges that lie on one curve, and
//! keeps a history of it.
//!
//! Where the C++ walks through a map in the order of addresses, the order here is that of insertion.

mod edges;
mod faces;
mod tools;

use occt_brepbuilder2::history::History;
use occt_brepbuilder2::brep_lib;
use occt_shapeanalysis::prelude::*;
use occt_shapeanalysis::shape_analysis::ShapeAnalysisEdge;
use occt_shapefix::{ShapeFixFace, ShapeFixShell};

use tools::{clear_rts, find, max, Lists};

use crate::Result;

pub struct UnifySameDomain {
    init_shape: Shape,
    lin_tol: f64,
    ang_tol: f64,
    unify_faces: bool,
    unify_edges: bool,
    concat_bsplines: bool,
    allow_internal: bool,
    safe_input_mode: bool,
    shape: Shape,
    context: HReShape,
    keep_shapes: MapOfShape,
    /// Faces that are plane within the tolerance, with their plane.
    face_plane_map: IndexedDataMapOfShape<HSurface>,
    /// The faces at each edge of the shape at the start.
    ef_map: Lists,
    face_new_face: IndexedDataMapOfShape<Shape>,
    history: History,
}

impl Default for UnifySameDomain {
    fn default() -> Self {
        UnifySameDomain {
            init_shape: Shape::default(),
            lin_tol: CONFUSION,
            ang_tol: precision::angular(),
            unify_faces: true,
            unify_edges: true,
            concat_bsplines: false,
            allow_internal: false,
            safe_input_mode: true,
            shape: Shape::default(),
            context: HReShape::new(),
            keep_shapes: MapOfShape::new(),
            face_plane_map: IndexedDataMapOfShape::new(),
            ef_map: Lists::new(),
            face_new_face: IndexedDataMapOfShape::new(),
            history: History::new(),
        }
    }
}

/// SetFixWireModes: the repair of the wires leaves the edges as they are.
fn set_fix_wire_modes(sff: &mut ShapeFixFace) {
    let m = &mut sff.fix_wire_tool().modes;
    m.fix_self_intersection = 0;
    m.fix_non_adjacent_intersecting_edges = 0;
    m.fix_lacking = 0;
    m.fix_notched_edges = 0;
    m.modify_topology = false;
    m.modify_remove_loop = 0;
    m.fix_gaps_by_ranges = false;
    m.fix_small = 0;
}

impl UnifySameDomain {
    pub fn new() -> Self {
        Self::default()
    }

    pub fn from_shape(shape: Shape, unify_edges: bool, unify_faces: bool, concat_bsplines: bool) -> Self {
        let mut u = Self::new();
        u.initialize(shape, unify_edges, unify_faces, concat_bsplines);
        u
    }

    /// Initialize: another shape; the tolerances and the other modes stay.
    pub fn initialize(&mut self, shape: Shape, unify_edges: bool, unify_faces: bool, concat_bsplines: bool) {
        self.init_shape = shape.clone();
        self.shape = shape;
        self.unify_edges = unify_edges;
        self.unify_faces = unify_faces;
        self.concat_bsplines = concat_bsplines;
        self.context.clear();
        self.keep_shapes.clear();
        self.face_plane_map.clear();
        self.ef_map.clear();
        self.face_new_face.clear();
        self.history.clear();
    }

    /// AllowInternalEdges: kept edges may lie inside of the new faces.
    pub fn allow_internal_edges(&mut self, value: bool) {
        self.allow_internal = value;
    }
    /// SetSafeInputMode: vertices and faces of the input are copied before they are changed.
    pub fn set_safe_input_mode(&mut self, value: bool) {
        self.safe_input_mode = value;
    }
    /// KeepShape: an edge or a vertex that is not joined away.
    pub fn keep_shape(&mut self, shape: &Shape) {
        if matches!(shape.shape_type(), ShapeEnum::Edge | ShapeEnum::Vertex) {
            self.keep_shapes.add(shape);
        }
    }
    pub fn keep_shapes(&mut self, shapes: &[Shape]) {
        shapes.iter().for_each(|s| self.keep_shape(s));
    }
    pub fn set_linear_tolerance(&mut self, value: f64) {
        self.lin_tol = value;
    }
    pub fn set_angular_tolerance(&mut self, value: f64) {
        self.ang_tol = if value < precision::angular() { precision::angular() } else { value };
    }
    pub fn shape(&self) -> &Shape {
        &self.shape
    }
    pub fn history(&self) -> &History {
        &self.history
    }

    /// Build. When it fails the shape is as far as it came.
    pub fn build(&mut self) -> Result<()> {
        if self.init_shape.is_null() {
            return Ok(());
        }
        top_exp::map_shapes_and_ancestors(&self.init_shape, ShapeEnum::Edge, ShapeEnum::Face, &mut self.ef_map);
        if self.unify_faces {
            self.unify_all_faces()?;
        }
        if self.unify_edges {
            self.unify_all_edges()?;
        }
        self.fill_history();
        Ok(())
    }

    /// CheckSharedVertices: vertices with more than two edges, and kept ones, stay.
    fn shared_vertices(&self, edges: &[Shape], vertex_edges: &Lists) -> Result<MapOfShape> {
        let sae = ShapeAnalysisEdge::new();
        let mut seen = MapOfShape::new();
        let mut shared = MapOfShape::new();
        for e in edges {
            for v in [sae.first_vertex(&as_e(e)), sae.last_vertex(&as_e(e))] {
                if !seen.add(&v) && (find(vertex_edges, &v)?.len() > 2 || self.keep_shapes.contains(&v)) {
                    shared.add(&v);
                }
            }
        }
        Ok(shared)
    }

    /// UnifyEdges: joins the edges, then repairs the faces and shells they are in.
    fn unify_all_edges(&mut self) -> Result<()> {
        let ctx = self.context.clone();
        let res = ctx.apply(&self.shape);
        if res.is_null() {
            self.shape = res;
            return Ok(());
        }
        let mut edge_faces = Lists::new();
        top_exp::map_shapes_and_ancestors(&res, ShapeEnum::Edge, ShapeEnum::Face, &mut edge_faces);
        let one = std::slice::from_ref(&res);
        let vertex_edges = tools::unique_ancestors(one, ShapeEnum::Vertex, ShapeEnum::Edge);
        let vertex_faces = tools::unique_ancestors(one, ShapeEnum::Vertex, ShapeEnum::Face);
        if self.safe_input_mode {
            // UpdateMapOfShapes: what the kept shapes have become is kept too.
            let kept: Vec<Shape> = self.keep_shapes.iter().cloned().collect();
            for s in kept {
                let n = ctx.apply(&s);
                if !n.is_null() && !n.is_same(&s) {
                    self.keep_shapes.add(&n);
                }
            }
        }
        let seq_edges = edge_faces.keys().to_vec();
        let shared = self.shared_vertices(&seq_edges, &vertex_edges)?;
        self.merge_seq(&seq_edges, &vertex_faces, &shared)?;
        let mut changed_faces = IndexedMapOfShape::new();
        for (e, faces) in edge_faces.iter() {
            if ctx.is_recorded(e) {
                for f in faces {
                    changed_faces.add(f);
                }
            }
        }
        for f in changed_faces.iter() {
            let face = as_f(&ctx.apply(f));
            if face.is_null() {
                continue;
            }
            if !self.safe_input_mode && surface_of(&face).map(clear_rts).is_some_and(|s| matches!(&*s, Surface::Plane(_))) {
                // The missing pcurves on the plane, all found before the first is stored.
                let missing: Vec<(Edge, HCurve2d)> = Explorer::find(&face, ShapeEnum::Edge)
                    .filter_map(|e| brep_lib::missing_pcurve_on_plane(&as_e(&e), &face).map(|c| (as_e(&e), c)))
                    .collect();
                for (e, c) in missing {
                    Builder.update_edge_pcurve_face(&e, Some(c), &face, bt::tolerance_edge(&e))?;
                }
            }
            let mut sff = ShapeFixFace::from_face(&face)?;
            if self.safe_input_mode {
                sff.set_context(Some(ctx.clone()));
            }
            sff.set_precision(CONFUSION);
            sff.set_min_tolerance(CONFUSION);
            sff.set_max_tolerance(max(1., CONFUSION * 1000.));
            sff.modes.fix_orientation = 0;
            sff.modes.fix_add_natural_bound = 0;
            sff.modes.fix_intersecting_wires = 0;
            sff.modes.fix_loop_wires = 0;
            sff.modes.fix_split_face = 0;
            sff.modes.fix_periodic_degenerated = 0;
            set_fix_wire_modes(&mut sff);
            sff.perform()?;
            tools::lay_holes_into_outline(sff.face())?;
            ctx.replace(&face, sff.face());
        }
        if !changed_faces.is_empty() {
            let mut res1 = ctx.apply(&res);
            let mut is_changed = false;
            for sh in Explorer::find(&res1, ShapeEnum::Shell) {
                let mut sfsh = ShapeFixShell::new();
                sfsh.fix_face_orientation(&as_shell(&sh), true, false)?;
                if !sfsh.shell().is_same(&sh) {
                    ctx.replace(&sh, sfsh.shell());
                    is_changed = true;
                }
            }
            if is_changed {
                res1 = ctx.apply(&res1);
            }
            ctx.replace(&self.shape, &res1);
        }
        self.shape = ctx.apply(&self.shape);
        Ok(())
    }

    /// FillHistory: what became of the vertices, edges, faces and solids.
    fn fill_history(&mut self) {
        let ctx_history = self.context.history();
        let mut usd = History::new();
        let map = |s: &Shape| {
            let mut m = IndexedMapOfShape::new();
            if !s.is_null() {
                for t in [ShapeEnum::Vertex, ShapeEnum::Edge, ShapeEnum::Face, ShapeEnum::Solid] {
                    top_exp::map_shapes(s, t, &mut m);
                }
            }
            m
        };
        let (input, result) = (map(&self.init_shape), map(&self.shape));
        for s in input.iter() {
            if result.contains(s) {
                continue;
            }
            let mut removed = true;
            for image in ctx_history.modified(s) {
                if result.contains(image) {
                    if !image.is_same(s) {
                        usd.add_modified(s, image);
                    }
                    removed = false;
                }
            }
            if removed {
                usd.remove(s);
            }
        }
        self.history.merge(&usd);
    }
}
