// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! `ModelingAlgorithms/TKBO/BOPAlgo/BOPAlgo_MakeConnected.{hxx,cxx}`: glues shapes that touch, so that they share the
//! parts between them, tells which shapes lie on either side of each part, and makes the whole periodic.

use std::collections::HashMap;

use occt_bopds::GlueEnum;
use occt_topo::top_exp::map_shapes_all;
use occt_topo::{Builder as BRepBuilder, DataMapOfShape, Explorer, IndexedMapOfShape, Orientation, Shape, ShapeEnum};

use crate::bopalgo::builder::Builder;
use crate::bopalgo::make_periodic::{MakePeriodic, PeriodicityParams};
use crate::error::{BopAlertKind, BopReport};
use crate::history::History;
use crate::shape_ext::OrientedShapeKey;
use crate::tools;

/// `BOPAlgo_MakeConnected`
#[derive(Default)]
pub struct MakeConnected {
    report: BopReport,
    run_parallel: bool,
    arguments: Vec<Shape>,
    /// All shapes of the arguments.
    all_inputs: IndexedMapOfShape,
    periodicity: MakePeriodic,
    /// The shapes on the side of a face, an edge or a vertex that its orientation says.
    materials: HashMap<OrientedShapeKey, Vec<Shape>>,
    origins: DataMapOfShape<Vec<Shape>>,
    glue_history: History,
    history: History,
    glued: Shape,
    /// The same after it was made periodic and repeated.
    periodic: Shape,
}

impl MakeConnected {
    pub fn new() -> Self {
        Self { run_parallel: occt_bopds::bopalgo::Options::get_parallel_mode(), ..Self::default() }
    }

    pub fn clear(&mut self) {
        let run_parallel = self.run_parallel;
        self.periodicity.clear();
        *self = Self { run_parallel, periodicity: std::mem::take(&mut self.periodicity), ..Self::default() };
    }

    pub fn set_arguments(&mut self, arguments: Vec<Shape>) {
        self.arguments = arguments;
    }

    pub fn add_argument(&mut self, s: Shape) {
        self.arguments.push(s);
    }

    pub fn arguments(&self) -> &[Shape] {
        &self.arguments
    }

    pub fn set_run_parallel(&mut self, flag: bool) {
        self.run_parallel = flag;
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

    /// The glued shape.
    pub fn shape(&self) -> &Shape {
        &self.glued
    }

    /// The glued shape after `make_periodic` and `repeat_shape`.
    pub fn periodic_shape(&self) -> &Shape {
        &self.periodic
    }

    pub fn periodicity_tool(&self) -> &MakePeriodic {
        &self.periodicity
    }

    pub fn history(&self) -> &History {
        &self.history
    }

    pub fn modified(&self, s: &Shape) -> &[Shape] {
        self.history.modified(s)
    }

    /// The shapes of the arguments that a shape of the result comes from.
    pub fn origins(&self, s: &Shape) -> &[Shape] {
        self.origins.seek(s).map_or(&[], Vec::as_slice)
    }

    pub fn materials_on_positive_side(&self, s: &Shape) -> &[Shape] {
        self.materials_on(s, Orientation::Forward)
    }

    pub fn materials_on_negative_side(&self, s: &Shape) -> &[Shape] {
        self.materials_on(s, Orientation::Reversed)
    }

    fn materials_on(&self, s: &Shape, side: Orientation) -> &[Shape] {
        self.materials.get(&OrientedShapeKey(s.oriented(side))).map_or(&[], Vec::as_slice)
    }

    pub fn perform(&mut self) {
        self.check_data();
        if !self.has_errors() {
            self.make_connected();
        }
        if !self.has_errors() {
            self.associate_materials();
        }
    }

    /// The arguments must have one dimension.
    fn check_data(&mut self) {
        let (mut shapes, mut fence) = (Vec::new(), Default::default());
        for s in &self.arguments {
            tools::treat_compound(s, &mut shapes, Some(&mut fence));
        }
        if shapes.is_empty() {
            self.report.add_error(BopAlertKind::TooFewArguments);
        } else if shapes.iter().any(|s| tools::dimension(s) != tools::dimension(&shapes[0])) {
            self.report.add_error(BopAlertKind::MultiDimensionalArguments);
        }
    }

    fn make_connected(&mut self) {
        if let [s] = &self.arguments[..] {
            self.periodic = s.clone();
        } else {
            let mut gluer = Builder::new();
            gluer.set_arguments(self.arguments.clone());
            gluer.set_glue(GlueEnum::Shift);
            gluer.set_run_parallel(self.run_parallel);
            gluer.set_non_destructive(true);
            gluer.perform();
            if gluer.has_errors() {
                let all = BRepBuilder.make_compound().into_shape();
                for s in &self.arguments {
                    let _ = BRepBuilder.add(&all, s);
                }
                self.report.add_error_with_shape(BopAlertKind::UnableToGlue, all);
                return;
            }
            self.periodic = gluer.shape().clone();
            let said = |s: &Shape| (gluer.modified(s), gluer.generated(s), gluer.is_deleted(s));
            self.glue_history.merge(&History::from_algorithm(gluer.arguments(), said));
            self.history.merge(&self.glue_history);
        }
        self.glued = self.periodic.clone();
        self.fill_origins();
    }

    fn fill_origins(&mut self) {
        self.origins.clear();
        if self.all_inputs.is_empty() {
            for s in &self.arguments {
                map_shapes_all(s, &mut self.all_inputs, true, true);
            }
        }
        for s in self.all_inputs.iter().filter(|s| History::is_supported_type(s)) {
            for image in self.history.modified(s).iter().chain(self.history.generated(s)) {
                let of_image = self.origins.bound_or_default(image);
                if !of_image.contains(s) {
                    of_image.push(s.clone());
                }
            }
        }
    }

    fn associate_materials(&mut self) {
        self.materials.clear();
        let mut shapes = Vec::new();
        tools::treat_compound(&self.periodic, &mut shapes, Some(&mut Default::default()));
        let element = match shapes.first().map(Shape::shape_type) {
            Some(ShapeEnum::Solid | ShapeEnum::CompSolid) => ShapeEnum::Face,
            Some(ShapeEnum::Face | ShapeEnum::Shell) => ShapeEnum::Edge,
            Some(ShapeEnum::Edge | ShapeEnum::Wire) => ShapeEnum::Vertex,
            _ => return,
        };
        for s in &shapes {
            let origin = self.origins.seek(s).and_then(|l| l.first()).unwrap_or(s);
            for e in Explorer::find(s, element) {
                self.materials.entry(OrientedShapeKey(e)).or_default().push(origin.clone());
            }
        }
    }

    /// `Update`: the history, the origins and the sides after the shape has been made periodic or repeated.
    fn update(&mut self) {
        self.history.clear();
        self.history.merge(&self.glue_history);
        self.history.merge(self.periodicity.history());
        self.fill_origins();
        self.associate_materials();
    }

    pub fn make_periodic(&mut self, params: PeriodicityParams) {
        if self.has_errors() {
            return;
        }
        self.periodicity.clear();
        self.periodicity.set_shape(self.glued.clone());
        self.periodicity.params = params;
        self.periodicity.set_run_parallel(self.run_parallel);
        self.periodicity.perform();
        if self.periodicity.has_errors() {
            self.report.add_warning_with_shape(BopAlertKind::UnableToMakePeriodic, self.periodic.clone());
            return;
        }
        self.periodic = self.periodicity.shape().clone();
        self.update();
    }

    /// Whether there is a periodic shape; without one there is a warning.
    fn is_periodic(&mut self) -> bool {
        if self.has_errors() {
            return false;
        }
        let is = !self.periodicity.shape().is_null() && !self.periodicity.has_errors();
        if !is {
            self.report.add_warning_with_shape(BopAlertKind::ShapeIsNotPeriodic, self.periodic.clone());
        }
        is
    }

    /// Adds copies of the periodic shape in one direction (0 x, 1 y, 2 z).
    pub fn repeat_shape(&mut self, direction_id: i32, times: i32) {
        if self.is_periodic() {
            self.periodic = self.periodicity.repeat_shape(direction_id, times).clone();
            self.update();
        }
    }

    pub fn clear_repetitions(&mut self) {
        if self.is_periodic() {
            self.periodicity.clear_repetitions();
            self.periodic = self.periodicity.shape().clone();
            self.update();
        }
    }
}
