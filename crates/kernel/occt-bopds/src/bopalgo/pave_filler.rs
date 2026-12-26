// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! Port of `BOPAlgo_PaveFiller.{hxx,cxx}`, `BOPAlgo_GlueEnum.hxx`, and
//! `BOPAlgo_SectionAttribute.hxx` (OCCT 8.0.2).
//!
//! Licensed under LGPL-2.1-only WITH OCCT-exception-1.0, following OCCT 8.0.2.

use occt_topo::nc_map::{IntMap, IntSet};
use std::collections::{HashMap, HashSet};

use occt_inttools::Context;
use occt_topo::{Shape, ShapeEnum};

use crate::bopalgo::algo::{Algo, PISteps};
use crate::bopalgo::alerts::{AlertKind, Report};
use crate::bopalgo::options::Options;
use crate::error::{Error, Result};
use crate::bopds::{Iterator as BOPDSIterator, Pair, DS};

/// Gluing mode (`BOPAlgo_GlueEnum`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum GlueEnum {
    #[default]
    Off,
    Shift,
    Full,
}

/// Section curve/pcurve flags (`BOPAlgo_SectionAttribute`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct SectionAttribute {
    pub approximation: bool,
    pub pcurve_on_s1: bool,
    pub pcurve_on_s2: bool,
}

impl Default for SectionAttribute {
    fn default() -> Self {
        Self {
            approximation: true,
            pcurve_on_s1: true,
            pcurve_on_s2: true,
        }
    }
}

/// Stored minimum distance between an edge range and a face.
#[derive(Debug, Clone, Copy)]
pub struct EdgeRangeDistance {
    pub first: f64,
    pub last: f64,
    pub distance: f64,
}

/// Operation indices for progress analysis.
pub mod pi_op {
    pub const PREPARE: usize = 0;
    pub const PERFORM_VV: usize = 1;
    pub const PERFORM_VE: usize = 2;
    pub const PERFORM_EE: usize = 3;
    pub const PERFORM_VF: usize = 4;
    pub const PERFORM_EF: usize = 5;
    pub const REPEAT_INTERSECTION: usize = 6;
    pub const FORCE_INTERF_EE: usize = 7;
    pub const FORCE_INTERF_EF: usize = 8;
    pub const PERFORM_FF: usize = 9;
    pub const MAKE_SPLIT_EDGES: usize = 10;
    pub const MAKE_BLOCKS: usize = 11;
    pub const MAKE_PCURVES: usize = 12;
    pub const PROCESS_DE: usize = 13;
    pub const LAST: usize = 14;
}

/// Intersection phase of Boolean operations (`BOPAlgo_PaveFiller`).
pub struct PaveFiller {
    pub(crate) options: Options,
    pub(crate) arguments: Vec<Shape>,
    pub(crate) ds: Option<DS>,
    pub(crate) iterator: Option<BOPDSIterator>,
    pub(crate) context: Context,
    pub(crate) section_attribute: SectionAttribute,
    pub(crate) fpb_done: IntMap<HashSet<u64>>,
    pub(crate) increased_ss: IntSet,
    pub(crate) verts_to_avoid_extension: IntSet,
    pub(crate) distances: HashMap<Pair, Vec<EdgeRangeDistance>>,
    pub(crate) non_destructive: bool,
    pub(crate) is_primary: bool,
    pub(crate) avoid_build_pcurve: bool,
    pub(crate) glue: GlueEnum,
    /// The level of check of `BOPAlgo_CheckerSI`, when this is its base.
    pub(crate) self_check: Option<i32>,
    /// See [`PaveFiller::as_occt`].
    pub(crate) is_as_occt: bool,
    /// The step that failed and why, when `IntersectionFailed` was added.
    failure: Option<String>,
}

impl Default for PaveFiller {
    fn default() -> Self {
        Self::new()
    }
}

impl PaveFiller {
    pub fn new() -> Self {
        Self {
            options: Options::new(),
            arguments: Vec::new(),
            ds: None,
            iterator: None,
            context: Context::new(),
            section_attribute: SectionAttribute::default(),
            fpb_done: IntMap::new(),
            increased_ss: IntSet::new(),
            verts_to_avoid_extension: IntSet::new(),
            distances: HashMap::new(),
            non_destructive: false,
            is_primary: true,
            avoid_build_pcurve: false,
            glue: GlueEnum::Off,
            self_check: None,
            is_as_occt: false,
            failure: None,
        }
    }

    /// Not in OCCT: for callers that are no boolean and are to have the very result of OCCT. It crosses edges and faces as
    /// OCCT does, without the search for lost crossings (see [`occt_inttools::FaceFace::set_as_occt`]), and pairs that it cannot
    /// cross leave a warning.
    pub fn as_occt() -> Self {
        Self { is_as_occt: true, ..Self::new() }
    }

    pub fn is_as_occt(&self) -> bool {
        self.is_as_occt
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

    pub fn non_destructive(&self) -> bool {
        self.non_destructive
    }

    pub fn set_glue(&mut self, glue: GlueEnum) {
        self.glue = glue;
    }

    pub fn glue(&self) -> GlueEnum {
        self.glue
    }

    pub fn set_is_primary(&mut self, flag: bool) {
        self.is_primary = flag;
    }

    pub fn is_primary(&self) -> bool {
        self.is_primary
    }

    pub fn set_avoid_build_pcurve(&mut self, flag: bool) {
        self.avoid_build_pcurve = flag;
    }

    pub fn is_avoid_build_pcurve(&self) -> bool {
        self.avoid_build_pcurve
    }

    pub fn set_section_attribute(&mut self, attr: SectionAttribute) {
        self.section_attribute = attr;
    }

    pub fn section_attribute(&self) -> &SectionAttribute {
        &self.section_attribute
    }

    pub fn set_fuzzy_value(&mut self, fuzz: f64) {
        self.options.set_fuzzy_value(fuzz);
    }

    pub fn fuzzy_value(&self) -> f64 {
        self.options.fuzzy_value()
    }

    pub fn set_run_parallel(&mut self, flag: bool) {
        self.options.set_run_parallel(flag);
    }

    pub fn set_use_obb(&mut self, flag: bool) {
        self.options.set_use_obb(flag);
    }

    pub fn use_obb(&self) -> bool {
        self.options.use_obb()
    }

    pub fn has_errors(&self) -> bool {
        self.options.has_errors()
    }

    pub fn has_warnings(&self) -> bool {
        self.options.has_warnings()
    }

    /// Why the filler ended with `IntersectionFailed`.
    pub fn failure(&self) -> Option<&str> {
        self.failure.as_deref()
    }

    pub fn clear(&mut self) {
        self.options.clear();
        self.failure = None;
        self.iterator = None;
        self.ds = None;
        self.fpb_done.clear();
        self.increased_ss.clear();
        self.verts_to_avoid_extension.clear();
        self.distances.clear();
    }

    pub fn ds(&self) -> &DS {
        self.ds.as_ref().expect("PaveFiller DS not initialized")
    }

    pub fn ds_opt(&self) -> Option<&DS> {
        self.ds.as_ref()
    }

    pub fn ds_mut(&mut self) -> &mut DS {
        self.ds.as_mut().expect("PaveFiller DS not initialized")
    }

    pub fn report(&self) -> &Report {
        self.options.report()
    }

    pub fn context(&self) -> &Context {
        &self.context
    }

    pub fn context_mut(&mut self) -> &mut Context {
        &mut self.context
    }

    pub(crate) fn init(&mut self) -> Result<()> {
        if let Some(level) = self.self_check {
            return self.init_self_check(level);
        }
        if self.arguments.is_empty() {
            self.options.add_error(AlertKind::TooFewArguments);
            return Ok(());
        }
        for s in &self.arguments {
            if s.is_null() {
                self.options.add_error(AlertKind::NullInputShapes);
                return Ok(());
            }
        }
        self.clear();

        let fuzz = self.options.fuzzy_value();
        let mut ds = DS::new();
        ds.set_arguments(self.arguments.clone());
        ds.init_with(fuzz, self.options.run_parallel())?;

        self.context = Context::new();

        let mut iter = BOPDSIterator::new();
        iter.set_run_parallel(self.options.run_parallel());
        iter.prepare(&ds, Some(&mut self.context), self.options.use_obb(), fuzz)?;

        self.ds = Some(ds);
        self.iterator = Some(iter);

        self.set_non_destructive_auto();
        Ok(())
    }

    pub fn perform(&mut self) {
        self.perform_internal();
    }

    pub(crate) fn perform_internal(&mut self) {
        self.perform_watched(&mut |_, _| {});
    }

    /// `PerformInternal`, which calls `watch` with the name of each step after it.
    pub fn perform_watched(&mut self, watch: &mut dyn FnMut(&'static str, &Self)) {
        /// The steps with what OCCT does right after them; the first one with an error ends the work. A step that
        /// fails gives the error that OCCT's `Perform` gives for an exception.
        type Step = (&'static str, fn(&mut PaveFiller) -> Result<()>);
        const STEPS: [Step; 18] = [
            ("init", |f| f.init()),
            ("prepare", |f| f.prepare()),
            ("vv", |f| f.perform_vv()),
            ("ve", |f| f.then_update_sd(PaveFiller::perform_ve)),
            ("ee", |f| f.then_update_sd(PaveFiller::perform_ee)),
            ("vf", |f| f.then_update_sd(PaveFiller::perform_vf)),
            ("ef", |f| {
                f.then_update_sd(PaveFiller::perform_ef)?;
                if !f.has_errors() {
                    f.update_interfs_with_sd_vertices();
                }
                Ok(())
            }),
            ("repeat", |f| f.repeat_intersection()),
            ("force_ee", |f| f.force_interf_ee()),
            ("force_ef", |f| f.force_interf_ef()),
            ("ff", |f| f.perform_ff()),
            ("shared", |f| {
                f.update_blocks_with_shared_vertices()?;
                f.ds_mut().refine_face_info_in();
                Ok(())
            }),
            ("split_edges", |f| f.then_update_sd(PaveFiller::make_split_edges)),
            ("blocks", |f| f.make_blocks()),
            ("release", |f| {
                f.check_self_interference();
                f.update_interfs_with_sd_vertices();
                f.ds_mut().release_pave_blocks();
                f.ds_mut().refine_face_info_on();
                Ok(())
            }),
            ("micro", |f| f.remove_micro_edges()),
            ("pcurves", |f| f.make_pcurves()),
            ("de", |f| f.process_de()),
        ];
        for (name, step) in STEPS {
            if let Err(e) = step(self) {
                self.failure = Some(format!("{name}: {e}"));
                self.options.add_error(AlertKind::IntersectionFailed);
            }
            if self.has_errors() {
                return;
            }
            watch(name, self);
        }
    }

    fn then_update_sd(&mut self, step: fn(&mut Self) -> Result<()>) -> Result<()> {
        step(self)?;
        if !self.has_errors() {
            self.update_pave_blocks_with_sd_vertices();
        }
        Ok(())
    }

    pub(crate) fn repeat_intersection(&mut self) -> Result<()> {
        let mut extra_interf: IntSet = IntSet::new();
        {
            let ds = self.ds();
            let nb_s = ds.nb_source_shapes() as i32;
            for i in 0..nb_s {
                if ds.shape_info(i).shape_type() != ShapeEnum::Vertex {
                    continue;
                }
                if self.increased_ss.contains(&i) {
                    extra_interf.insert(i);
                    continue;
                }
                if let Some(n_vsd) = ds.has_shape_sd(i) {
                    if self.increased_ss.contains(&n_vsd) {
                        extra_interf.insert(i);
                    }
                }
            }
        }
        if extra_interf.is_empty() {
            return Ok(());
        }

        if let (Some(ds), Some(iter)) = (&self.ds, &mut self.iterator) {
            iter.intersect_ext(ds, &extra_interf)?;
        }

        self.perform_vv()?;
        if self.has_errors() {
            return Ok(());
        }
        self.update_pave_blocks_with_sd_vertices();

        self.perform_ve()?;
        if self.has_errors() {
            return Ok(());
        }
        self.update_pave_blocks_with_sd_vertices();

        self.perform_vf()?;
        if self.has_errors() {
            return Ok(());
        }
        self.update_pave_blocks_with_sd_vertices();
        self.update_interfs_with_sd_vertices();
        Ok(())
    }

    /// `AddIntersectionFailedWarning`.
    pub(crate) fn add_intersection_failed_warning(&mut self, s1: &Shape, s2: &Shape) {
        self.options.report_mut().add_warning_with_shapes(AlertKind::IntersectionOfPairOfShapesFailed, &[s1, s2]);
    }

    /// Whether two shapes of the DS cross is not known, so there is no right result. (OCCT warns and goes on, as if they did
    /// not cross.)
    pub(crate) fn fail_at_pair(&mut self, n1: i32, n2: i32, why: &Error) {
        let Some(ds) = &self.ds else { return };
        if self.is_as_occt {
            let (s1, s2) = (ds.shape(n1).clone(), ds.shape(n2).clone());
            self.add_intersection_failed_warning(&s1, &s2);
        } else {
            let kind = AlertKind::IntersectionOfPairOfShapesFailed;
            self.options.report_mut().add_error_with_shapes(kind, &[ds.shape(n1), ds.shape(n2)], why.to_string());
            self.failure.get_or_insert_with(|| format!("shapes {n1} and {n2}: {why}"));
        }
    }

    /// A warning about two shapes of the DS.
    pub(crate) fn warn_of_pair(&mut self, kind: AlertKind, n1: i32, n2: i32) {
        if let Some(ds) = &self.ds {
            self.options.report_mut().add_warning_with_shapes(kind, &[ds.shape(n1), ds.shape(n2)]);
        }
    }
}

impl Algo for PaveFiller {
    fn options(&self) -> &Options {
        &self.options
    }

    fn options_mut(&mut self) -> &mut Options {
        &mut self.options
    }

    fn perform(&mut self) {
        PaveFiller::perform(self);
    }

    fn fill_pi_constants(&self, whole: f64, steps: &mut PISteps) {
        if !self.non_destructive {
            steps.set_step(pi_op::PREPARE, whole / 100.0);
        }
    }

    fn fill_pi_steps(&self, steps: &mut PISteps) {
        let Some(iter) = &self.iterator else {
            return;
        };
        let mut iter_clone_vv = iter.expected_length();
        let _ = &mut iter_clone_vv;
        let _ = ShapeEnum::Vertex;
        let _ = (steps,);
    }
}
