// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! `ModelingAlgorithms/TKBO/BOPAlgo/BOPAlgo_MakePeriodic.{hxx,cxx}`: makes a shape look the same on its opposite sides in
//! x, y or z, so that copies of it fit to each other, and repeats it.

use occt_bnd::BndBox;
use occt_bopds::{Algo, GlueEnum, PaveFiller};
use occt_brepbuilder2::modifier::Transform;
use occt_gp::{precision, Pnt, Trsf, Vec3};
use occt_prim::api::MakeBox;
use occt_topo::top_exp::map_shapes_all;
use occt_topo::{Builder as BRepBuilder, DataMapOfShape, IndexedMapOfShape, MapOfShape, Shape};

use crate::bopalgo::builder::Builder;
use crate::bopalgo::operation::Operation;
use crate::brepalgoapi::{BooleanOperation, BuilderAlgo, SplitterApi};
use crate::error::{BopAlertKind, BopReport, Error, Result};
use crate::history::History;

type Twins = DataMapOfShape<Vec<Shape>>;

/// The directions in which a shape is to be periodic. A direction is 0 for x, 1 for y and 2 for z.
#[derive(Clone, Debug, PartialEq)]
pub struct PeriodicityParams {
    periodic: [bool; 3],
    period: [f64; 3],
    is_trimmed: [bool; 3],
    period_first: [f64; 3],
}

impl Default for PeriodicityParams {
    fn default() -> Self {
        Self { periodic: [false; 3], period: [0.0; 3], is_trimmed: [true; 3], period_first: [0.0; 3] }
    }
}

/// `ToDirectionID`
fn direction(id: i32) -> usize {
    (id % 3).unsigned_abs() as usize
}

impl PeriodicityParams {
    pub fn make_periodic(&mut self, direction_id: i32, is_periodic: bool, period: f64) {
        let id = direction(direction_id);
        self.periodic[id] = is_periodic;
        self.period[id] = if is_periodic { period } else { 0.0 };
    }

    pub fn is_periodic(&self, direction_id: i32) -> bool {
        self.periodic[direction(direction_id)]
    }

    pub fn period(&self, direction_id: i32) -> f64 {
        let id = direction(direction_id);
        if self.periodic[id] { self.period[id] } else { 0.0 }
    }

    /// Whether the shape fits into one period already. If not, it is cut at `first` and a period after it. Only for a
    /// direction that is periodic.
    pub fn set_trimmed(&mut self, direction_id: i32, is_trimmed: bool, first: f64) {
        let id = direction(direction_id);
        if self.periodic[id] {
            self.is_trimmed[id] = is_trimmed;
            self.period_first[id] = if is_trimmed { 0.0 } else { first };
        }
    }

    pub fn is_input_trimmed(&self, direction_id: i32) -> bool {
        self.is_trimmed[direction(direction_id)]
    }

    pub fn period_first(&self, direction_id: i32) -> f64 {
        let id = direction(direction_id);
        if self.is_trimmed[id] { 0.0 } else { self.period_first[id] }
    }
}

/// `BOPAlgo_MakePeriodic`
pub struct MakePeriodic {
    report: BopReport,
    run_parallel: bool,
    input_shape: Shape,
    pub params: PeriodicityParams,
    /// The periodic shape, which is repeated.
    shape: Shape,
    repeated_shape: Shape,
    repeat_period: [f64; 3],
    repeated_twins: Twins,
    /// Which shapes on opposite sides are the same.
    twins: Twins,
    split_history: History,
    history: History,
}

impl Default for MakePeriodic {
    fn default() -> Self {
        Self::new()
    }
}

impl MakePeriodic {
    pub fn new() -> Self {
        Self {
            report: BopReport::new(),
            run_parallel: occt_bopds::bopalgo::Options::get_parallel_mode(),
            input_shape: Shape::default(),
            params: PeriodicityParams::default(),
            shape: Shape::default(),
            repeated_shape: Shape::default(),
            repeat_period: [0.0; 3],
            repeated_twins: Twins::new(),
            twins: Twins::new(),
            split_history: History::new(),
            history: History::new(),
        }
    }

    /// `Clear()`. As in OCCT, the pairs of the same shapes stay.
    pub fn clear(&mut self) {
        self.report.clear();
        self.params = PeriodicityParams::default();
        self.shape = Shape::default();
        self.split_history.clear();
        self.history.clear();
        self.clear_repetitions();
    }

    pub fn set_shape(&mut self, shape: Shape) {
        self.input_shape = shape;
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

    pub fn shape(&self) -> &Shape {
        &self.shape
    }

    pub fn repeated_shape(&self) -> &Shape {
        &self.repeated_shape
    }

    pub fn history(&self) -> &History {
        &self.history
    }

    /// The shapes on the opposite sides that are the same as this one.
    pub fn twins(&self, s: &Shape) -> &[Shape] {
        let twins = if self.repeated_twins.is_empty() { &self.twins } else { &self.repeated_twins };
        twins.seek(s).map_or(&[], Vec::as_slice)
    }

    pub fn perform(&mut self) {
        if !(0..3).any(|i| self.params.is_periodic(i) && self.params.period(i) >= precision::confusion()) {
            self.report.add_error(BopAlertKind::NoPeriodicityRequired);
            return;
        }
        if self.trim().is_err() {
            self.report.add_error_with_shape(BopAlertKind::UnableToTrim, self.input_shape.clone());
        }
        if self.has_errors() {
            return;
        }
        if self.make_identical().is_err() {
            self.report.add_error_with_shape(BopAlertKind::UnableToMakeIdentical, self.shape.clone());
        }
    }

    /// Cuts the shape where it is longer than a period.
    fn trim(&mut self) -> Result<()> {
        if (0..3).all(|i| self.params.is_input_trimmed(i)) {
            return Ok(());
        }
        let mut b = BndBox::new();
        occt_bnd::brep_bnd_lib::add(&self.input_shape, &mut b, true).map_err(|_| Error::Failed("BRepBndLib::Add"))?;
        b.enlarge(0.1 * b.square_extent().sqrt());
        let (x1, y1, z1, x2, y2, z2) = b.get().map_err(|_| Error::Failed("BOPAlgo_MakePeriodic::Trim"))?;
        let (mut min, mut max) = ([x1, y1, z1], [x2, y2, z2]);
        for (i, id) in (0..3).enumerate().filter(|&(_, id)| !self.params.is_input_trimmed(id)) {
            min[i] = self.params.period_first(id);
            max[i] = self.params.period_first(id) + self.params.period(id);
        }
        let corner = |c: [f64; 3]| Pnt::new(c[0], c[1], c[2]);
        let trim_box = MakeBox::from_corners(&corner(min), &corner(max))
            .solid()
            .map_err(|_| Error::Failed("BRepPrimAPI_MakeBox"))?
            .into_shape();
        let mut common = BooleanOperation::with_shapes(self.input_shape.clone(), trim_box.clone(), Operation::Common);
        common.set_run_parallel(self.run_parallel);
        common.build();
        if common.has_errors() {
            self.report.merge(common.report());
            self.report.add_error_with_shape(BopAlertKind::UnableToTrim, compound(&[self.input_shape.clone(), trim_box])?);
            return Ok(());
        }
        self.shape = common.shape().clone();
        // Of the object only.
        self.split_history = merged(&said_by(std::slice::from_ref(&self.input_shape), &common));
        Ok(())
    }

    fn make_identical(&mut self) -> Result<()> {
        if self.shape.is_null() {
            self.shape = self.input_shape.clone();
        }
        // What lies on the positive side is copied to the negative one, one direction after the other.
        for i in (0..3).filter(|&i| self.params.is_periodic(i)).collect::<Vec<_>>() {
            let moved = Transform::new(&self.shape, &shift(i, -self.params.period(i)), false)?;
            if let Some((h, _)) = self.split_shape(vec![moved.shape()?.clone()])? {
                self.split_history.merge(&h);
            }
        }
        if self.has_errors() {
            return Ok(());
        }
        self.split_positive()?;
        self.history = merged(&self.split_history);
        Ok(())
    }

    /// Copies what lies on the negative side to the positive one, and finds the shapes that are the same.
    fn split_positive(&mut self) -> Result<()> {
        let subs = supported_shapes(&self.shape);
        let mut tools = Vec::new();
        let mut translated: Vec<Vec<Shape>> = vec![Vec::new(); subs.len()];
        for i in (0..3).filter(|&i| self.params.is_periodic(i)) {
            let translator = Transform::new(&self.shape, &shift(i, self.params.period(i)), false)?;
            tools.push(translator.shape()?.clone());
            for (s, l) in subs.iter().zip(&mut translated) {
                l.push(translator.modified_shape(s)?);
            }
        }
        let Some((shape_history, tools_history)) = self.split_shape(tools)? else { return Ok(()) };
        let (shape_history, tools_history) = (merged(&shape_history), merged(&tools_history));
        self.split_history.merge(&shape_history);
        for (s, moved) in subs.iter().zip(&translated) {
            let s = match shape_history.modified(s) {
                [] => s,
                [image] => image,
                _ => continue,
            };
            for split in moved.iter().flat_map(|t| tools_history.modified(t)) {
                add_twin(s, split, &mut self.twins);
                add_twin(split, s, &mut self.twins);
            }
        }
        Ok(())
    }

    /// Splits the shape by the tools, so that both have the same geometry where they meet: that of the tools. Gives the
    /// history of the shape and that of the tools; `None` after an error, which the report has.
    fn split_shape(&mut self, tools: Vec<Shape>) -> Result<Option<(History, History)>> {
        let mut pf = PaveFiller::new();
        let mut arguments = tools.clone();
        arguments.push(self.shape.clone());
        pf.set_arguments(arguments.clone());
        pf.set_glue(GlueEnum::Shift);
        pf.set_non_destructive(true);
        pf.set_run_parallel(self.run_parallel);
        pf.perform();
        if pf.has_errors() {
            self.report.merge(pf.options().report());
            self.report.add_error_with_shape(BopAlertKind::UnableToMakeIdentical, compound(&arguments)?);
            return Ok(None);
        }
        let mut splitter = SplitterApi::new();
        splitter.set_arguments(vec![self.shape.clone()]);
        splitter.set_tools(tools.clone());
        splitter.set_glue(GlueEnum::Shift);
        splitter.set_run_parallel(self.run_parallel);
        splitter.build_with_filler(pf);
        if splitter.has_errors() {
            self.report.merge(splitter.report());
            self.report.add_error_with_shape(BopAlertKind::UnableToMakeIdentical, compound(&arguments)?);
            return Ok(None);
        }
        let histories = (said_by(std::slice::from_ref(&self.shape), &splitter), said_by(&tools, &splitter));
        self.shape = splitter.shape().clone();
        Ok(Some(histories))
    }

    /// Adds copies of the shape in one direction, before it when `times` is negative. Each call goes on from the last.
    pub fn repeat_shape(&mut self, direction_id: i32, times: i32) -> &Shape {
        if self.repeated_shape.is_null() {
            self.repeated_shape = self.shape.clone();
        }
        if self.params.is_periodic(direction_id) && times != 0 && self.repeat(direction_id, times).is_err() {
            self.report.add_warning_with_shape(BopAlertKind::UnableToRepeat, self.repeated_shape.clone());
        }
        &self.repeated_shape
    }

    fn repeat(&mut self, direction_id: i32, times: i32) -> Result<()> {
        let id = direction(direction_id);
        if self.repeat_period[id] < precision::confusion() {
            self.repeat_period[id] = self.params.period(direction_id);
        }
        let period = self.repeat_period[id];
        let subs = supported_shapes(&self.repeated_shape);
        // Each copy counts as generated from the shape.
        let mut translation = History::new();
        subs.iter().for_each(|s| translation.add_generated(s, s));
        let mut shapes = vec![self.repeated_shape.clone()];
        let n = times.unsigned_abs();
        for i in 1..=n {
            let by = f64::from(times.signum()) * f64::from(i) * period;
            let translator = Transform::new(&self.repeated_shape, &shift(id as i32, by), false)?;
            shapes.push(translator.shape()?.clone());
            for s in &subs {
                translation.add_generated(s, &translator.modified_shape(s)?);
            }
        }
        self.history.merge(&translation);

        let mut gluer = Builder::new();
        gluer.set_arguments(shapes.clone());
        gluer.set_glue(GlueEnum::Full);
        gluer.set_run_parallel(self.run_parallel);
        gluer.perform();
        if gluer.has_errors() {
            self.report.add_warning_with_shape(BopAlertKind::UnableToRepeat, compound(&shapes)?);
            return Ok(());
        }
        self.repeated_shape = gluer.shape().clone();
        self.repeat_period[id] += f64::from(n) * period;
        let gluing = History::from_algorithm(&shapes, |s| (gluer.modified(s), gluer.generated(s), gluer.is_deleted(s)));
        self.history.merge(&gluing);
        self.update_twins(&translation, &gluing);
        Ok(())
    }

    fn update_twins(&mut self, translation: &History, gluing: &History) {
        if self.twins.is_empty() {
            return;
        }
        let old = if self.repeated_twins.is_empty() { &self.twins } else { &self.repeated_twins };
        let mut new = Twins::new();
        let mut done = MapOfShape::new();
        for (s, twins) in old.iter() {
            done.add(s);
            // Each group once.
            if twins.iter().any(|t| done.contains(t)) {
                continue;
            }
            let mut group = IndexedMapOfShape::new();
            for g in std::iter::once(s).chain(twins).flat_map(|t| translation.generated(t)) {
                match gluing.modified(g) {
                    [] => {
                        group.add(g);
                    }
                    images => images.iter().for_each(|m| {
                        group.add(m);
                    }),
                }
            }
            for a in group.iter() {
                *new.bound_or_default(a) = group.iter().filter(|b| !b.is_same(a)).cloned().collect();
            }
        }
        self.repeated_twins = new;
    }

    /// Forgets the copies; the shape stays periodic.
    pub fn clear_repetitions(&mut self) {
        self.repeat_period = [0.0; 3];
        self.repeated_shape = Shape::default();
        self.repeated_twins.clear();
        self.history.clear();
        self.history.merge(&self.split_history);
    }
}

fn shift(direction_id: i32, by: f64) -> Trsf {
    let mut v = [0.0; 3];
    v[direction(direction_id)] = by;
    Trsf::translation(&Vec3::new(v[0], v[1], v[2]))
}

/// The shapes that a history can hold.
fn supported_shapes(s: &Shape) -> Vec<Shape> {
    let mut m = IndexedMapOfShape::new();
    map_shapes_all(s, &mut m, true, true);
    m.iter().filter(|s| History::is_supported_type(s)).cloned().collect()
}

fn said_by(arguments: &[Shape], b: &BuilderAlgo) -> History {
    History::from_algorithm(arguments, |s| (b.modified(s), b.generated(s), b.is_deleted(s)))
}

/// The history merged into an empty one: a shape that generated something is not removed in that.
fn merged(h: &History) -> History {
    let mut m = History::new();
    m.merge(h);
    m
}

fn compound(shapes: &[Shape]) -> Result<Shape> {
    let c = BRepBuilder.make_compound().into_shape();
    shapes.iter().try_for_each(|s| BRepBuilder.add(&c, s))?;
    Ok(c)
}

fn add_twin(s: &Shape, twin: &Shape, twins: &mut Twins) {
    let l = twins.bound_or_default(s);
    if !l.iter().any(|t| t.is_same(twin)) {
        l.push(twin.clone());
    }
}
