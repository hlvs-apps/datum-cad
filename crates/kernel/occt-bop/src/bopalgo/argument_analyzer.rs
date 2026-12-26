// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! Port of OCCT 8.0.2 `ModelingAlgorithms/TKBO/BOPAlgo/BOPAlgo_ArgumentAnalyzer.{hxx,lxx,cxx}`,
//! `BOPAlgo_CheckResult.{hxx,cxx}` and `BOPAlgo_CheckStatus.hxx`: whether shapes can go into a boolean.
//! Licensed under LGPL-2.1-only WITH OCCT-exception-1.0.

use occt_bopds::boptools::{AlgoTools, AlgoTools3D};
use occt_check::validate_edge::EdgeOnFace;
use occt_brepextrema::DistShapeShape;
use occt_extrema2::gen_ext_ps::{ExtAlgo, ExtFlag};
use occt_geom::{GeomCurve, GeomSurface, Shape as Continuity};
use occt_gp::precision;
use occt_inttools::EdgeEdge;
use occt_topo::brep::tool as brep_tool;
use occt_topo::top_exp::map_shapes_all;
use occt_topo::{Explorer, Face, IndexedMapOfShape, Orientation, Shape, ShapeEnum};

use crate::bopalgo::builder_face::BuilderFace;
use crate::bopalgo::checker_si::CheckerSI;
use crate::bopalgo::operation::Operation;
use crate::error::{Error, Result};
use crate::shape_ext::{IndexedSet, ShapeExt, ShapeKey};
use crate::tools;

/// `BOPAlgo_CheckStatus`
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum CheckStatus {
    CheckUnknown,
    BadType,
    SelfIntersect,
    TooSmallEdge,
    NonRecoverableFace,
    IncompatibilityOfVertex,
    IncompatibilityOfEdge,
    IncompatibilityOfFace,
    OperationAborted,
    GeomAbsC0,
    InvalidCurveOnSurface,
    NotValid,
}

/// `BOPAlgo_CheckResult`: the first of each pair stands for the first shape, the second for the second.
#[derive(Clone, Debug)]
pub struct CheckResult {
    pub status: CheckStatus,
    pub shapes: [Shape; 2],
    pub faulty: [Vec<Shape>; 2],
    pub max_distance: [f64; 2],
    pub max_parameter: [f64; 2],
}

impl CheckResult {
    pub fn new(status: CheckStatus) -> Self {
        CheckResult {
            status,
            shapes: Default::default(),
            faulty: Default::default(),
            max_distance: [0.0; 2],
            max_parameter: [0.0; 2],
        }
    }
    /// A result about sub-shapes of one of the two shapes.
    fn of(status: CheckStatus, which: usize, shape: &Shape, faulty: Vec<Shape>) -> Self {
        let mut r = Self::new(status);
        r.shapes[which] = shape.clone();
        r.faulty[which] = faulty;
        r
    }
}

fn each(s: &Shape, kind: ShapeEnum) -> impl Iterator<Item = Shape> {
    let mut e = Explorer::find(s, kind);
    std::iter::from_fn(move || {
        let r = e.more().then(|| e.current().clone());
        if r.is_some() {
            e.next();
        }
        r
    })
}

/// `BOPAlgo_ArgumentAnalyzer`. Only the tests that are switched on are run.
#[derive(Clone, Debug)]
pub struct ArgumentAnalyzer {
    shapes: [Shape; 2],
    empty: [bool; 2],
    /// `StopOnFirstFaulty()`
    pub stop_on_first: bool,
    /// `OperationType()`
    pub operation: Operation,
    pub argument_type_mode: bool,
    pub self_inter_mode: bool,
    pub small_edge_mode: bool,
    pub rebuild_face_mode: bool,
    /// Not implemented in OCCT: finds nothing.
    pub tangent_mode: bool,
    pub merge_vertex_mode: bool,
    pub merge_edge_mode: bool,
    pub continuity_mode: bool,
    pub curve_on_surface_mode: bool,
    /// See [`CheckerSI::as_occt`].
    as_occt: bool,
    run_parallel: bool,
    fuzzy_value: f64,
    result: Vec<CheckResult>,
    failure: Option<String>,
}

/// The vertices, edges and faces of a shape with their tolerances. The self check raises some of them, also where it is
/// told to leave its argument alone, and OCCT keeps them so: a check would change the body.
fn tolerances_of(s: &Shape) -> Vec<(Shape, f64)> {
    let mut parts = IndexedMapOfShape::new();
    map_shapes_all(s, &mut parts, true, true);
    (1..=parts.extent()).map(|i| parts.find_key(i)).filter_map(|x| Some((x.clone(), tolerance_of(x)?))).collect()
}

fn tolerance_of(part: &Shape) -> Option<f64> {
    let t = part.tshape()?;
    let of_vertex = t.vertex_data().map(|v| v.tolerance);
    of_vertex.or_else(|| t.edge_data().map(|e| e.tolerance)).or_else(|| t.face_data().map(|f| f.tolerance))
}

fn put_back(tolerances: &[(Shape, f64)]) {
    for (part, tolerance) in tolerances {
        // What has not changed is not written to.
        let Some(t) = part.tshape().filter(|_| tolerance_of(part) != Some(*tolerance)) else { continue };
        if let Some(mut v) = t.vertex_data_mut() {
            v.tolerance = *tolerance;
        } else if let Some(mut e) = t.edge_data_mut() {
            e.tolerance = *tolerance;
        } else if let Some(mut f) = t.face_data_mut() {
            f.tolerance = *tolerance;
        }
    }
}

impl Default for ArgumentAnalyzer {
    fn default() -> Self {
        Self::new()
    }
}

impl ArgumentAnalyzer {
    pub fn new() -> Self {
        ArgumentAnalyzer {
            shapes: Default::default(),
            empty: [false; 2],
            stop_on_first: false,
            operation: Operation::Unknown,
            argument_type_mode: false,
            self_inter_mode: false,
            small_edge_mode: false,
            rebuild_face_mode: false,
            tangent_mode: false,
            merge_vertex_mode: false,
            merge_edge_mode: false,
            continuity_mode: false,
            curve_on_surface_mode: false,
            as_occt: false,
            run_parallel: occt_bopds::Options::get_parallel_mode(),
            fuzzy_value: precision::confusion(),
            result: Vec::new(),
            failure: None,
        }
    }

    /// With the self check of OCCT, which does not look for lines that its intersector loses: see [`CheckerSI::as_occt`].
    pub fn as_occt() -> Self {
        ArgumentAnalyzer { as_occt: true, ..Self::new() }
    }

    pub fn set_shape1(&mut self, s: Shape) {
        self.shapes[0] = s;
    }
    pub fn set_shape2(&mut self, s: Shape) {
        self.shapes[1] = s;
    }
    pub fn shape1(&self) -> &Shape {
        &self.shapes[0]
    }
    pub fn shape2(&self) -> &Shape {
        &self.shapes[1]
    }
    pub fn set_run_parallel(&mut self, flag: bool) {
        self.run_parallel = flag;
    }
    pub fn set_fuzzy_value(&mut self, fuzz: f64) {
        self.fuzzy_value = fuzz.max(precision::confusion());
    }

    pub fn has_faulty(&self) -> bool {
        !self.result.is_empty()
    }
    /// `HasErrors()`: OCCT's analyzer never reports one; a check that failed is a faulty result.
    pub fn has_errors(&self) -> bool {
        false
    }
    /// `GetCheckResult()`. Self-intersections come in the order of the indices of the sub-shapes; OCCT gives them in
    /// the order of a hash map.
    pub fn check_result(&self) -> &[CheckResult] {
        &self.result
    }
    /// Why a check ended with `OperationAborted` or `CheckUnknown`, where that is known.
    pub fn failure(&self) -> Option<&str> {
        self.failure.as_deref()
    }

    /// `Perform()`
    pub fn perform(&mut self) {
        self.result.clear();
        self.failure = None;
        if let Err(e) = self.perform_checks() {
            self.failure = Some(e.to_string());
            self.result.push(CheckResult::new(CheckStatus::CheckUnknown));
        }
    }

    fn perform_checks(&mut self) -> Result<()> {
        for i in 0..2 {
            if !self.shapes[i].is_null() {
                self.empty[i] = AlgoTools3D::is_empty_shape(&self.shapes[i]);
            }
        }
        if self.argument_type_mode {
            self.test_types();
        }
        if self.self_inter_mode {
            self.test_self_interferences();
        }
        type Test = fn(&mut ArgumentAnalyzer) -> Result<()>;
        let tests: [(bool, Test); 6] = [
            (self.small_edge_mode, Self::test_small_edge),
            (self.rebuild_face_mode, Self::test_rebuild_face),
            (self.merge_vertex_mode, |me| me.test_merge_sub_shapes(ShapeEnum::Vertex)),
            (self.merge_edge_mode, |me| me.test_merge_sub_shapes(ShapeEnum::Edge)),
            (self.continuity_mode, Self::test_continuity),
            (self.curve_on_surface_mode, Self::test_curve_on_surface),
        ];
        for (on, test) in tests {
            if on && (self.result.is_empty() || !self.stop_on_first) {
                test(self)?;
            }
        }
        Ok(())
    }

    /// The shapes that are there, with their places.
    fn given(&self) -> Vec<(usize, Shape)> {
        (0..2).filter(|&i| !self.shapes[i].is_null()).map(|i| (i, self.shapes[i].clone())).collect()
    }

    fn test_types(&mut self) {
        let [s1, s2] = self.shapes.clone();
        let mut bad = CheckResult::new(CheckStatus::BadType);
        let is_bad = match (s1.is_null(), s2.is_null()) {
            (true, true) => true,
            (true, false) | (false, true) => {
                let i = if s1.is_null() { 1 } else { 0 };
                bad.shapes[0] = if i == 0 { s1 } else { s2 };
                self.empty[i] || self.operation != Operation::Unknown
            }
            (false, false) if self.empty[0] || self.empty[1] => {
                for (i, s) in [s1, s2].into_iter().enumerate() {
                    if self.empty[i] {
                        bad.shapes[i] = s;
                    }
                }
                true
            }
            (false, false) => {
                let ((min1, max1), (min2, max2)) = (tools::dimensions(&s1), tools::dimensions(&s2));
                bad.shapes = [s1, s2];
                match self.operation {
                    Operation::Fuse => min1 != max1 || min2 != max2 || min1 != min2,
                    Operation::Cut => max1 > min2,
                    Operation::Cut21 => min1 < max2,
                    _ => false,
                }
            }
        };
        if is_bad {
            self.result.push(bad);
        }
    }

    fn test_self_interferences(&mut self) {
        for (i, s) in self.given() {
            if self.empty[i] {
                continue;
            }
            let mut checker = if self.as_occt { CheckerSI::as_occt() } else { CheckerSI::new() };
            checker.set_arguments(vec![s.clone()]);
            checker.set_run_parallel(self.run_parallel);
            checker.set_fuzzy_value(self.fuzzy_value);
            let tolerances = tolerances_of(&s);
            checker.perform();
            put_back(&tolerances);
            if let Some(ds) = checker.ds() {
                for (n1, n2) in checker.interferences() {
                    if ds.is_new_shape(n1) || ds.is_new_shape(n2) {
                        continue;
                    }
                    let mut faulty = vec![ds.shape(n1).clone()];
                    if !faulty[0].is_same(ds.shape(n2)) {
                        faulty.push(ds.shape(n2).clone());
                    }
                    self.result.push(CheckResult::of(CheckStatus::SelfIntersect, i, &s, faulty));
                }
            }
            if checker.has_errors() {
                self.failure = checker.failure().map(str::to_string);
                self.result.push(CheckResult::of(CheckStatus::OperationAborted, i, &s, vec![s.clone()]));
            }
        }
    }

    fn test_small_edge(&mut self) -> Result<()> {
        for (i, s) in self.given() {
            for e in each(&s, ShapeEnum::Edge).filter_map(|e| e.as_edge()) {
                if brep_tool::degenerated(&e) || !AlgoTools::is_micro_edge(&e, true)? {
                    continue;
                }
                let other = &self.shapes[1 - i];
                if self.operation == Operation::Section && !other.is_null() && !has_vertex_on(e.as_shape(), other)? {
                    continue;
                }
                let faulty = vec![e.as_shape().clone()];
                self.result.push(CheckResult::of(CheckStatus::TooSmallEdge, i, &s, faulty));
                if self.stop_on_first {
                    return Ok(());
                }
            }
        }
        Ok(())
    }

    /// Whether every face comes out as one face again when it is built anew from its edges.
    fn test_rebuild_face(&mut self) -> Result<()> {
        if matches!(self.operation, Operation::Section | Operation::Unknown) {
            return Ok(());
        }
        for (i, s) in self.given() {
            for face in each(&s, ShapeEnum::Face).filter_map(|f| f.as_face()) {
                if is_rebuilt(&face)? {
                    continue;
                }
                let faulty = vec![face.as_shape().clone()];
                self.result.push(CheckResult::of(CheckStatus::NonRecoverableFace, i, &s, faulty));
                if self.stop_on_first {
                    return Ok(());
                }
            }
        }
        Ok(())
    }

    /// `TestMergeSubShapes`: a vertex or edge of one shape that is the same place as several of the other.
    fn test_merge_sub_shapes(&mut self, kind: ShapeEnum) -> Result<()> {
        if self.shapes.iter().any(|s| s.is_null()) || self.empty[0] || self.empty[1] {
            return Ok(());
        }
        let status = match kind {
            ShapeEnum::Vertex => CheckStatus::IncompatibilityOfVertex,
            _ => CheckStatus::IncompatibilityOfEdge,
        };
        let once = |s: &Shape| -> Vec<Shape> {
            let mut set = IndexedSet::new();
            each(s, kind).for_each(|x| {
                set.add(ShapeKey(x));
            });
            set.iter().map(|k| k.0.clone()).collect()
        };
        let (seq1, seq2) = (once(&self.shapes[0]), once(&self.shapes[1]));
        let mut equal = vec![false; seq1.len() * seq2.len()];
        for (i, s1) in seq1.iter().enumerate() {
            for (j, s2) in seq2.iter().enumerate() {
                equal[i * seq2.len() + j] = is_same_place(s1, s2)?;
            }
        }
        for (i, s1) in seq1.iter().enumerate() {
            let same: Vec<Shape> = (0..seq2.len()).filter(|j| equal[i * seq2.len() + j]).map(|j| seq2[j].clone()).collect();
            if same.len() > 1 && self.push_merged(status, vec![s1.clone()], same) {
                return Ok(());
            }
        }
        for (j, s2) in seq2.iter().enumerate() {
            let same: Vec<Shape> = (0..seq1.len()).filter(|i| equal[i * seq2.len() + j]).map(|i| seq1[i].clone()).collect();
            if same.len() > 1 && self.push_merged(status, same, vec![s2.clone()]) {
                return Ok(());
            }
        }
        Ok(())
    }

    /// Adds the result; true when it is the last one wanted.
    fn push_merged(&mut self, status: CheckStatus, faulty1: Vec<Shape>, faulty2: Vec<Shape>) -> bool {
        let mut r = CheckResult::new(status);
        r.shapes = self.shapes.clone();
        r.faulty = [faulty1, faulty2];
        self.result.push(r);
        self.stop_on_first
    }

    /// `TestContinuity`: curves and surfaces with a kink.
    fn test_continuity(&mut self) -> Result<()> {
        for (i, s) in self.given() {
            let mut kinked = IndexedSet::new();
            for e in each(&s, ShapeEnum::Edge).filter_map(|e| e.as_edge()) {
                if brep_tool::degenerated(&e) {
                    continue;
                }
                // OCCT reads the curve through a null handle when there is none.
                let (curve, _, _) = brep_tool::curve_transformed(&e)?;
                if curve.ok_or(Error::Failed("an edge without a 3D curve"))?.continuity() == Continuity::C0 {
                    kinked.add(ShapeKey(e.as_shape().clone()));
                }
            }
            for f in each(&s, ShapeEnum::Face).filter_map(|f| f.as_face()) {
                let surface = brep_tool::surface_transformed(&f)?;
                if surface.ok_or(Error::Failed("a face without a surface"))?.continuity() == Continuity::C0 {
                    kinked.add(ShapeKey(f.as_shape().clone()));
                }
            }
            for k in kinked.iter() {
                self.result.push(CheckResult::of(CheckStatus::GeomAbsC0, i, &s, vec![k.0.clone()]));
            }
        }
        Ok(())
    }

    /// `TestCurveOnSurface`: edges whose curve on a face lies further from their 3D curve than their tolerance.
    fn test_curve_on_surface(&mut self) -> Result<()> {
        for (i, s) in self.given() {
            for f in each(&s, ShapeEnum::Face).filter_map(|f| f.as_face()) {
                for e in each(f.as_shape(), ShapeEnum::Edge).filter_map(|e| e.as_edge()) {
                    let mut check = EdgeOnFace::new(&e, &f)?;
                    check.perform();
                    if check.is_done() && check.max_distance() > brep_tool::tolerance_edge(&e) {
                        let faulty = vec![e.as_shape().clone(), f.as_shape().clone()];
                        let mut r = CheckResult::of(CheckStatus::InvalidCurveOnSurface, i, &s, faulty);
                        r.max_distance[i] = check.max_distance();
                        r.max_parameter[i] = check.max_parameter();
                        self.result.push(r);
                    }
                }
            }
        }
        Ok(())
    }
}

/// Whether a vertex of the edge lies on the shape, within the tolerances.
fn has_vertex_on(edge: &Shape, shape: &Shape) -> Result<bool> {
    for v in each(edge, ShapeEnum::Vertex).filter_map(|v| v.as_vertex()) {
        let dist = DistShapeShape::new(v.as_shape(), shape, ExtFlag::MinMax, ExtAlgo::Grad, 1)?;
        if !dist.is_done() {
            continue;
        }
        for i in 1..=dist.nb_solution() {
            let support = dist.support_on_shape2(i)?;
            let tolerance = match support.shape_type() {
                ShapeEnum::Vertex => support.as_vertex().map(|v| brep_tool::tolerance_vertex(&v)),
                ShapeEnum::Edge => support.as_edge().map(|e| brep_tool::tolerance_edge(&e)),
                ShapeEnum::Face => support.as_face().map(|f| brep_tool::tolerance_face(&f)),
                _ => None,
            };
            if dist.value()? < brep_tool::tolerance_vertex(&v) + tolerance.unwrap_or(0.0) {
                return Ok(true);
            }
        }
    }
    Ok(false)
}

fn is_rebuilt(face: &Face) -> Result<bool> {
    let forward = face.as_shape().oriented(Orientation::Forward);
    let mut edges = Vec::new();
    let mut nb_start = 0;
    for e in each(&forward, ShapeEnum::Edge) {
        nb_start += 1;
        if e.orientation() == Orientation::Internal {
            edges.push(e.oriented(Orientation::Forward));
            edges.push(e.oriented(Orientation::Reversed));
        } else {
            edges.push(e);
        }
    }
    let mut builder = BuilderFace::new();
    builder.set_face(face);
    builder.set_shapes(edges);
    builder.perform()?;
    Ok(match builder.areas() {
        [area] => each(area, ShapeEnum::Edge).count() == nb_start,
        _ => false,
    })
}

/// Two vertices within their tolerances, or two edges with a common part along them.
fn is_same_place(s1: &Shape, s2: &Shape) -> Result<bool> {
    if let (Some(v1), Some(v2)) = (s1.as_vertex(), s2.as_vertex()) {
        let reach = brep_tool::tolerance_vertex(&v1) + brep_tool::tolerance_vertex(&v2);
        return Ok(brep_tool::pnt(&v1).distance(&brep_tool::pnt(&v2)) <= reach);
    }
    let (Some(e1), Some(e2)) = (s1.as_edge(), s2.as_edge()) else { return Ok(false) };
    let mut ee = EdgeEdge::from_edges(e1, e2);
    ee.perform()?;
    Ok(ee.is_done() && ee.common_parts().iter().any(|c| c.shape_type() == ShapeEnum::Edge))
}
