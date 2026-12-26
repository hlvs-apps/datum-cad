// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! `BRepAlgoAPI_Algo` and `BRepAlgoAPI_BuilderAlgo`: arguments, options, result and history, which the other operations
//! share.

use std::collections::HashSet;

use occt_bopds::{GlueEnum, PaveFiller, SectionAttribute, DS};
use occt_gp::precision;
use occt_shapeupgrade::UnifySameDomain;
use occt_topo::{Shape, ShapeEnum};

use crate::bopalgo::{Builder, RemoveFeatures};
use crate::error::{BopReport, Result};
use crate::history::History;
use crate::shape_ext::ShapeKey;

/// General Fuse: all pieces of all arguments (`BRepAlgoAPI_BuilderAlgo`).
pub struct BuilderAlgo {
    is_done: bool,
    shape: Shape,
    report: BopReport,
    run_parallel: bool,
    fuzzy_value: f64,
    use_obb: bool,
    arguments: Vec<Shape>,
    non_destructive: bool,
    glue: GlueEnum,
    check_inverted: bool,
    fill_history: bool,
    history: Option<History>,
    /// What `simplify_result` joined.
    simplifier_history: Option<History>,
    /// The intersections, kept for the questions about section edges.
    filler: Option<PaveFiller>,
    /// Faces of the arguments that have a piece in one place.
    one_domain: Vec<(Shape, Shape)>,
}

/// The options that a result depends on.
#[derive(PartialEq)]
pub(crate) struct Options {
    fuzzy_value: f64,
    use_obb: bool,
    non_destructive: bool,
    glue: GlueEnum,
    check_inverted: bool,
    fill_history: bool,
}

impl Default for BuilderAlgo {
    fn default() -> Self {
        Self::new()
    }
}

impl BuilderAlgo {
    pub fn new() -> Self {
        Self {
            is_done: false,
            shape: Shape::default(),
            report: BopReport::new(),
            run_parallel: occt_bopds::bopalgo::Options::get_parallel_mode(),
            fuzzy_value: precision::confusion(),
            use_obb: false,
            arguments: Vec::new(),
            non_destructive: false,
            glue: GlueEnum::Off,
            check_inverted: true,
            fill_history: true,
            history: None,
            simplifier_history: None,
            filler: None,
            one_domain: Vec::new(),
        }
    }

    pub fn set_arguments(&mut self, args: Vec<Shape>) {
        self.arguments = args;
    }

    pub fn arguments(&self) -> &[Shape] {
        &self.arguments
    }

    pub fn set_non_destructive(&mut self, flag: bool) {
        self.non_destructive = flag;
    }

    pub fn set_glue(&mut self, glue: GlueEnum) {
        self.glue = glue;
    }

    pub fn set_check_inverted(&mut self, check: bool) {
        self.check_inverted = check;
    }

    pub fn set_run_parallel(&mut self, flag: bool) {
        self.run_parallel = flag;
    }

    pub fn run_parallel(&self) -> bool {
        self.run_parallel
    }

    pub fn set_fuzzy_value(&mut self, fuzz: f64) {
        self.fuzzy_value = fuzz.max(precision::confusion());
    }

    pub fn set_use_obb(&mut self, use_obb: bool) {
        self.use_obb = use_obb;
    }

    pub fn set_to_fill_history(&mut self, flag: bool) {
        self.fill_history = flag;
    }

    pub(crate) fn options(&self) -> Options {
        Options {
            fuzzy_value: self.fuzzy_value,
            use_obb: self.use_obb,
            non_destructive: self.non_destructive,
            glue: self.glue,
            check_inverted: self.check_inverted,
            fill_history: self.fill_history,
        }
    }

    /// `Clear()`: the operation is to be done anew.
    pub(crate) fn clear(&mut self) {
        self.is_done = false;
        self.shape = Shape::default();
        self.report.clear();
        self.history = None;
        self.simplifier_history = None;
        self.filler = None;
        self.one_domain.clear();
    }

    pub(crate) fn report_mut(&mut self) -> &mut BopReport {
        &mut self.report
    }

    /// `IntersectShapes(Args)`. `None` when it failed; the report has the reason.
    pub(crate) fn intersect_shapes(&mut self, args: Vec<Shape>, attribute: Option<SectionAttribute>) -> Option<PaveFiller> {
        let mut pf = PaveFiller::new();
        pf.set_arguments(args);
        pf.set_run_parallel(self.run_parallel);
        pf.set_fuzzy_value(self.fuzzy_value);
        pf.set_non_destructive(self.non_destructive);
        pf.set_glue(self.glue);
        pf.set_use_obb(self.use_obb);
        if let Some(a) = attribute {
            pf.set_section_attribute(a);
        }
        pf.perform();
        self.report.merge(pf.report());
        (!self.report.has_errors()).then_some(pf)
    }

    /// The first half of `BuildResult()`: the options of the builder.
    pub(crate) fn set_options_of(&self, b: &mut Builder) {
        b.set_run_parallel(self.run_parallel);
        b.set_check_inverted(self.check_inverted);
        b.set_to_fill_history(self.fill_history);
    }

    pub(crate) fn set_options_of_features(&self, rf: &mut RemoveFeatures) {
        rf.set_run_parallel(self.run_parallel);
        rf.set_to_fill_history(self.fill_history);
    }

    /// The second half of `BuildResult()`: what the builder has made.
    pub(crate) fn take_result(&mut self, b: &mut Builder) {
        self.report.merge(b.report());
        if !b.has_errors() {
            // Merged into an empty history: a shape that generated something is not removed in that, though nothing of
            // it is left.
            let history = b.history().map(|h| {
                let mut merged = History::new();
                merged.merge(h);
                merged
            });
            self.set_result(b.shape().clone(), history);
        }
        for faces in b.origins.values().filter(|faces| faces.len() > 1 && faces[0].shape_type() == ShapeEnum::Face) {
            for (k, one) in faces.iter().enumerate() {
                self.one_domain.extend(faces[k + 1..].iter().map(|other| (one.clone(), other.clone())));
            }
        }
        self.filler = b.pave_filler.take();
    }

    /// `Done()`
    pub(crate) fn set_result(&mut self, shape: Shape, history: Option<History>) {
        self.is_done = true;
        self.shape = shape;
        self.history = history.filter(|_| self.fill_history);
    }

    pub fn build(&mut self) {
        self.clear();
        if let Some(pf) = self.intersect_shapes(self.arguments.clone(), None) {
            let mut b = Builder::new();
            b.set_arguments(self.arguments.clone());
            self.set_options_of(&mut b);
            b.perform_with_filler(pf);
            self.take_result(&mut b);
        }
    }

    /// `SimplifyResult`: edges on one curve and faces on one surface become one each. The angle is the greatest between
    /// the normals or the tangents at the place where they are joined.
    pub fn simplify_result(&mut self, unify_edges: bool, unify_faces: bool, angular_tol: f64) -> Result<()> {
        if self.has_errors() || (!unify_edges && !unify_faces) {
            return Ok(());
        }
        let mut unifier = UnifySameDomain::from_shape(self.shape.clone(), unify_edges, unify_faces, true);
        unifier.set_linear_tolerance(self.fuzzy_value);
        unifier.set_angular_tolerance(angular_tol);
        unifier.set_safe_input_mode(self.non_destructive);
        unifier.allow_internal_edges(false);
        unifier.build()?;
        self.shape = unifier.shape().clone();
        if let Some(h) = &mut self.history {
            h.merge(unifier.history());
        }
        self.simplifier_history = Some(unifier.history().clone());
        Ok(())
    }

    pub fn is_done(&self) -> bool {
        self.is_done
    }

    pub fn shape(&self) -> &Shape {
        &self.shape
    }

    pub fn report(&self) -> &BopReport {
        &self.report
    }

    pub fn has_errors(&self) -> bool {
        self.report.has_errors()
    }

    pub fn has_warnings(&self) -> bool {
        self.report.has_warnings()
    }

    /// The parts of the result that a vertex, edge, face or solid of an argument became. Nothing for a shape that came
    /// through as it was, and for one that is gone.
    pub fn modified(&self, s: &Shape) -> &[Shape] {
        self.history.as_ref().map_or(&[], |h| h.modified(s))
    }

    /// The new parts of the result that a shape of an argument gave rise to: section edges and vertices on a face, points
    /// of intersection on an edge.
    pub fn generated(&self, s: &Shape) -> &[Shape] {
        self.history.as_ref().map_or(&[], |h| h.generated(s))
    }

    /// Whether nothing of the shape is left in the result.
    pub fn is_deleted(&self, s: &Shape) -> bool {
        self.history.as_ref().is_some_and(|h| h.is_removed(s))
    }

    pub fn has_modified(&self) -> bool {
        self.history.as_ref().is_some_and(History::has_modified)
    }

    pub fn has_generated(&self) -> bool {
        self.history.as_ref().is_some_and(History::has_generated)
    }

    pub fn has_deleted(&self) -> bool {
        self.history.as_ref().is_some_and(History::has_removed)
    }

    pub fn history(&self) -> Option<&History> {
        self.history.as_ref()
    }

    /// The data structure of the last build (`DSFiller()->DS()`).
    pub fn ds(&self) -> Option<&DS> {
        self.filler.as_ref().map(PaveFiller::ds)
    }

    /// The edges along which faces of the arguments cross.
    pub fn section_edges(&self) -> Vec<Shape> {
        let Some(ds) = self.ds() else { return Vec::new() };
        let mut fence: HashSet<ShapeKey> = HashSet::new();
        let curves = ds.interf_ff().iter().flat_map(|ff| ff.curves());
        let mut edges = Vec::new();
        for e in curves.flat_map(|c| c.pave_blocks()).map(|pb| ds.shape(pb.borrow().edge())) {
            if !fence.insert(ShapeKey(e.clone())) || self.simplifier_history.as_ref().is_some_and(|h| h.is_removed(e)) {
                continue;
            }
            match self.simplifier_history.as_ref().map_or(&[][..], |h| h.modified(e)) {
                [] => edges.push(e.clone()),
                joined => edges.extend(joined.iter().filter(|e| fence.insert(ShapeKey((*e).clone()))).cloned()),
            }
        }
        edges
    }

    /// What the boolean has taken for one: two faces of the arguments that have a piece in one place, and an edge with a face
    /// that has a piece of it.
    pub fn in_one_place(&self) -> Vec<(Shape, Shape)> {
        let mut pairs = self.one_domain.clone();
        let Some(ds) = self.ds() else { return pairs };
        let is_source = |k: i32| k >= 0 && !ds.is_new_shape(k);
        for info in ds.face_info_pool().iter().filter(|info| is_source(info.index())) {
            let face = ds.shape(info.index());
            for pb in info.pave_blocks_in().iter().chain(info.pave_blocks_on().iter()) {
                let edges = match ds.common_block(pb) {
                    Some(block) => block.borrow().pave_blocks().iter().map(|pb| pb.borrow().original_edge()).collect(),
                    None => vec![pb.borrow().original_edge()],
                };
                pairs.extend(edges.into_iter().filter(|e| is_source(*e)).map(|e| (ds.shape(e).clone(), face.clone())));
            }
        }
        pairs
    }

    /// `HasAncestorFaceOn1` and `HasAncestorFaceOn2`: the faces of the first and second argument whose section the edge is.
    pub fn ancestor_faces(&self, e: &Shape) -> Option<(Shape, Shape)> {
        let ds = self.ds()?;
        let of_edge = |n: i32| n >= 0 && ds.shape(n).is_same(e);
        let ff = ds
            .interf_ff()
            .iter()
            .find(|ff| ff.curves().iter().flat_map(|c| c.pave_blocks()).any(|pb| of_edge(pb.borrow().edge())))?;
        Some((ds.shape(ff.index1()).clone(), ds.shape(ff.index2()).clone()))
    }
}
