// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! `XSAlgo_ShapeProcessor` and `DE_ShapeFixParameters`: the healing of shapes after reading and before writing, which the
//! crate `occt-shapeprocess` does.

use std::sync::Arc;

use super::{Binder, BinderResult, FinderProcess, TransientProcess};
use crate::error::{OrNull, Result, StepError};
use occt_brepbuilder::MakeEdge;
use occt_brepbuilder2::reshape::ReShape;
use occt_shapeanalysis::prelude::*;
use occt_shapeanalysis::shape_analysis::ShapeAnalysisEdge;
use occt_shapeanalysis::shape_extend::HMessages;
use occt_shapefix::ShapeFixEdge;
use occt_shapeprocess::shape_process::{perform, Operation, ShapeContext};

/// `DE_ShapeFixParameters`. A mode is -1 (`FixOrNot`: the tool decides), 0 (`NotFix`) or 1 (`Fix`).
#[derive(Clone, Debug, PartialEq)]
pub struct ShapeFixParameters {
    pub tolerance3d: f64,
    pub max_tolerance3d: f64,
    pub min_tolerance3d: f64,
    pub detalization_level: ShapeEnum,
    pub non_manifold: bool,
    /// The modes that are not -1, by the name of their parameter: `FixShape.CreateOpenSolidMode`.
    pub modes: Vec<(&'static str, i32)>,
}

impl Default for ShapeFixParameters {
    fn default() -> Self {
        Self {
            tolerance3d: 1e-6,
            max_tolerance3d: 1.,
            min_tolerance3d: 1e-7,
            detalization_level: ShapeEnum::Vertex,
            non_manifold: false,
            modes: vec![
                ("CreateOpenSolidMode", 0),
                ("AutoCorrectPrecisionMode", 1),
                ("ModifyTopologyMode", 0),
                ("ModifyGeometryMode", 1),
                ("ClosedWireMode", 1),
                ("PreferencePCurveMode", 1),
                ("FixEdgeSameParameterMode", 0),
                ("FixTailMode", 0),
                ("MaxTailAngle", 0),
                ("FixVertexPositionMode", 0),
            ],
        }
    }
}

/// `ShapeProcess::OperationsFlags`, as far as STEP uses them.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct ShapeOperations {
    /// Reading: `ShapeFix_Shape`.
    pub fix_shape: bool,
    /// Writing: every wire gets vertices of its own.
    pub split_common_vertex: bool,
    /// Writing: elementary surfaces of left-handed coordinates are turned.
    pub direct_faces: bool,
}

/// `XSAlgo_ShapeProcessor`.
#[derive(Clone, Default)]
pub struct ShapeProcessor {
    pub parameters: ShapeFixParameters,
    /// The surfaces of the faces that are put on the side that the file says, where OCCT may take the other one.
    pub by_sectors: Vec<HSurface>,
    /// What became of the parts of the last shape that was healed (`GetContext()->Map()`).
    modified: IndexedDataMapOfShape<Shape>,
    /// What was done with them (`GetContext()->Messages()`).
    messages: HMessages,
    /// The operators that failed on it, and with what. The others did their work.
    pub failed: Vec<String>,
}

/// A number as `%g` writes it: the healing gets its tolerances through a text and loses all digits but six.
fn six_digits(x: f64) -> String {
    format!("{x:.5e}")
}

/// The text of a message of the healing, by its key (`resources/SHMessage/SHAPE.us`).
fn text_of(key: &'static str) -> &'static str {
    match key {
        "Fix.SplitCommonVertex.MSG0" => "Wires with common vertex fixed",
        "FixAdvFace.FixLoopWire.MSG0" => "Wire was split on several wires",
        "FixAdvFace.FixMissingSeam.MSG0" => "Missing seam-edge added",
        "FixAdvFace.FixOrientation.MSG0" => "Face created with natural bounds",
        "FixAdvFace.FixOrientation.MSG11" => "Cannot orient wire",
        "FixAdvFace.FixOrientation.MSG5" => "Wire on face was reversed",
        "FixAdvFace.FixSmallAreaWire.MSG0" => "Null area wire detected, wire skipped",
        "FixAdvFace.FixSpotFace.MSG0" => "Spot face removed",
        "FixAdvFace.FixStripFace.MSG0" => "Strip face removed",
        "FixAdvShell.FixClosedFlag.MSG0" => "Shell has incorrect flag isClosed",
        "FixAdvShell.FixOrientation.MSG0" => "Faces were incorrectly oriented in the shell, corrected",
        "FixAdvShell.FixOrientation.MSG20" => "Impossible to orient faces in shell, several shells created",
        "FixAdvShell.FixOrientation.MSG30" => "Improperly connected shell split into parts",
        "FixAdvSolid.FixOrientation.MSG20" => "Orientation of shell(s) in solid was corrected",
        "FixAdvSolid.FixOrientation.MSG30" => "Improperly connected solid split into several parts",
        "FixAdvSolid.FixShell.MSG10" => "Solid cannot be created from an open shell",
        "FixAdvWire.FixIntersection.MSG10" => "Edges were intersecting, corrected",
        "FixAdvWire.FixIntersection.MSG5" => "Edge was self-intersecting, corrected",
        "FixAdvWire.FixSmall.MSG0" => "Small edge(s) removed",
        "FixEdge.SameParameter.MSG0" => "Not same parameter edge fixed",
        "FixWire.FixCurve3d.Removed" => "Incomplete edge (with no pcurves or 3d curve) removed",
        "FixWireframe.FixFixWireGaps.MSG0" => "Gaps in a wire fixed",
        "FixWireframe.FixSmallEdges.MSG0" => "Small edge removed",
        "FixWireframe.FixSmallEdges.MSG1" => "Small wire removed",
        "FixWireframe.FixSmallEdges.MSG2" => "Small face removed",
        _ => key,
    }
}

impl ShapeProcessor {
    /// What became of the parts of the last shape that was healed.
    pub fn modified(&self) -> &IndexedDataMapOfShape<Shape> {
        &self.modified
    }

    /// Heals a shape, with the tolerance and the largest tolerance of the file in [`ShapeProcessor::parameters`]. The new
    /// shapes of old ones are kept for [`ShapeProcessor::merge_transfer_info`].
    pub fn process_shape(&mut self, shape: &Shape, operations: ShapeOperations) -> Result<Shape> {
        self.modified = IndexedDataMapOfShape::new();
        self.messages = HMessages::new();
        self.failed.clear();
        if shape.is_null() {
            return Ok(shape.clone());
        }
        let p = &self.parameters;
        let mut context = ShapeContext::new(shape);
        context.until = p.detalization_level;
        context.non_manifold = p.non_manifold;
        context.by_sectors.clone_from(&self.by_sectors);
        context.resources.set("FixShape.Tolerance3d", six_digits(p.tolerance3d));
        context.resources.set("FixShape.MaxTolerance3d", six_digits(p.max_tolerance3d));
        context.resources.set("FixShape.MinTolerance3d", six_digits(p.min_tolerance3d));
        for (name, mode) in &p.modes {
            context.resources.set(&format!("FixShape.{name}"), mode);
        }
        let mut wanted = Vec::new();
        for (on, operation) in [
            (operations.fix_shape, Operation::FixShape),
            (operations.split_common_vertex, Operation::SplitCommonVertex),
            (operations.direct_faces, Operation::DirectFaces),
        ] {
            if on {
                wanted.push(operation);
            }
        }
        let done = perform(&mut context, &wanted);
        for (operation, error) in &context.failed {
            let error = StepError::from(error.clone());
            if error.is_unported() {
                return Err(error);
            }
            self.failed.push(format!("{}: {error}", operation.name()));
        }
        self.modified = context.map().clone();
        self.messages = context.messages.clone();
        Ok(if done { context.result().clone() } else { shape.clone() })
    }

    /// `addMessages`: what was said about a shape becomes warnings.
    fn add_messages(messages: &HMessages, shape: &Shape, binder: &mut Binder) {
        for key in messages.of(shape).unwrap_or_default() {
            binder.check.add_warning(text_of(key));
        }
    }

    /// Puts the healed shapes into the results of the entities from place `first` on, and the messages about them.
    pub fn merge_transfer_info(&self, tp: &mut TransientProcess, first: usize) -> Result<()> {
        if self.modified.is_empty() {
            return Ok(());
        }
        for place in first.max(1)..=tp.process.nb_mapped() {
            let Some(binder) = tp.process.map_item_mut(place) else { continue };
            let Some(original) = binder.own_shape().filter(|s| !s.is_null()).cloned() else { continue };
            if let Some(modified) = self.modified.seek(&original) {
                binder.set_shape(modified.clone())?;
            } else if !original.location().is_identity() {
                if let Some(modified) = self.modified.seek(&original.located(Location::default())) {
                    binder.set_shape(modified.clone())?;
                }
            } else {
                // Some of its edges may have changed.
                let mut reshape = ReShape::new();
                let mut has_modified_edges = false;
                for edge in Explorer::find(&original, ShapeEnum::Edge) {
                    if let Some(modified) = self.modified.seek(&edge) {
                        has_modified_edges = true;
                        reshape.replace(&edge, modified);
                    }
                }
                if has_modified_edges {
                    binder.set_shape(reshape.apply(&original, ShapeEnum::Shape)?)?;
                }
            }
            Self::add_messages(&self.messages, &original, binder);
        }
        Ok(())
    }

    /// Gives the original shapes the entities of the healed ones.
    pub fn merge_transfer_info_written(&self, fp: &mut FinderProcess) -> Result<()> {
        Self::merge_shape_transfer_info(fp, &self.modified, &self.messages)
    }

    /// `MergeShapeTransferInfo`: gives the original shapes the entities of those that were made of them.
    pub fn merge_shape_transfer_info(
        fp: &mut FinderProcess,
        modified: &IndexedDataMapOfShape<Shape>,
        messages: &HMessages,
    ) -> Result<()> {
        for (original, result) in modified.iter() {
            if fp.find(result).is_some() {
                Self::add_messages(messages, original, fp.process.find_else_bind(result));
            }
            let binder = match fp.find(result) {
                Some(binder) => binder.clone(),
                None => {
                    let mut binder = Binder::shape(result.clone());
                    // A shape that was split gets the entities of its pieces.
                    if original.shape_type() > result.shape_type() {
                        let mut list = Vec::new();
                        let mut last = Shape::default();
                        for sub in TIter::of(result) {
                            if let Some(entity) = fp.process.find_transient(&sub) {
                                list.push(entity);
                                last = sub;
                            }
                        }
                        match list.len() {
                            0 => {}
                            1 => binder = Binder::shape(last),
                            _ => binder.results.push(BinderResult::TransientList(list)),
                        }
                    }
                    Self::add_messages(messages, original, &mut binder);
                    binder
                }
            };
            match fp.process.find(original) {
                None => fp.process.bind(original, binder)?,
                Some(_) if original.is_same(result) => {}
                Some(_) => fp.process.find_else_bind(original).add_result(binder),
            }
        }
        Ok(())
    }

    /// Whether the curve of an edge on a face fits its curve in space and its vertices. One that does not is taken away, one
    /// that does nearly is mended. `is_never_same`: no edge counts as one whose curves have the same parameter before it was
    /// looked at (`Interface_Static "read.stdsameparameter.mode"`).
    pub fn check_pcurve(edge: &Edge, face: &Face, precision: f64, is_seam: bool, is_never_same: bool) -> Result<bool> {
        let analyzer = ShapeAnalysisEdge::new();
        let (Some(curve2d), u1, u2) = analyzer.pcurve_face(edge, face, false) else { return Ok(false) };
        let surface = bt::surface_transformed(face)?.or_null("the surface of a face")?;
        let (su1, su2, sv1, sv2) = surface.bounds();
        let (p1, p2) = (curve2d.value(u1)?, curve2d.value(u2)?);
        // One that goes further round than the surface does.
        let (dx, dy) = ((p1.x() - p2.x()).abs(), (p1.y() - p2.y()).abs());
        if dx / 8. > (su2 / 6. - su1 / 6.) || dy / 8. > (sv2 / 6. - sv1 / 6.) {
            ShapeBuildEdge::new().remove_pcurve_face(edge, face);
            return Ok(false);
        }

        let (curve3d, c1, c2) = analyzer.curve3d(edge, false);
        let (s1, s2) = (surface.value(p1.x(), p1.y())?, surface.value(p2.x(), p2.y())?);
        let (v1, v2) = (top_exp::first_vertex(edge, false), top_exp::last_vertex(edge, false));
        let (e1, e2) = match &curve3d {
            Some(c) => (c.value(c1)?, c.value(c2)?),
            None => (point_of(&v1)?, point_of(&v2)?),
        };
        if e1.distance(&s1) > precision || e2.distance(&s2) > precision {
            ShapeBuildEdge::new().remove_pcurve_face(edge, face);
            return Ok(false);
        }

        // An edge of its own shows how far the two curves are apart.
        if curve3d.is_none() {
            return Ok(false);
        }
        let mut tmp = make_edge_on_curve(edge)?;
        let b = Builder;
        if is_seam {
            let seam = match analyzer.pcurve_face(&edge.reversed(), face, false).0 {
                Some(c) if !Arc::ptr_eq(&c, &curve2d) => c,
                _ => Arc::new((*curve2d).clone()),
            };
            b.update_edge_pcurves_face(&tmp, Some(curve2d), Some(seam), face, 0.)?;
        } else {
            b.update_edge_pcurve_face(&tmp, Some(curve2d), face, 0.)?;
        }
        b.range_face(&tmp, face, u1, u2)?;
        b.same_range(&tmp, false)?;
        if is_never_same {
            b.same_parameter(&tmp, false)?;
        }
        let mut fixer = ShapeFixEdge::new();
        fixer.fix_same_parameter(&tmp, 0.)?;
        let mut tolerance = bt::tolerance_edge(&tmp);
        let mut same_range = bt::same_range(&tmp);
        let mut same_parameter = bt::same_parameter(&tmp);

        // A new curve is computed if they are too far apart. The better one is taken.
        let limit = 2. * precision;
        if tolerance > (if limit < 1. { limit } else { 1. }) || !same_range {
            let projected = make_edge_on_curve(edge)?;
            fixer.fix_add_pcurve_face(&projected, face, is_seam, precision)?;
            fixer.fix_same_parameter(&projected, 0.)?;
            let other = bt::tolerance_edge(&projected);
            if other < tolerance || !same_range {
                same_range = bt::same_range(&projected);
                same_parameter = bt::same_parameter(&projected);
                tolerance = other;
                tmp = projected;
            }
        }

        let (curve2d, u1, u2) = analyzer.pcurve_face(&tmp, face, false);
        if is_seam {
            let (seam, _, _) = analyzer.pcurve_face(&tmp.reversed(), face, false);
            let (first, second) = if edge.orientation() == Orientation::Reversed { (seam, curve2d) } else { (curve2d, seam) };
            b.update_edge_pcurves_face(edge, first, second, face, tolerance)?;
        } else {
            b.update_edge_pcurve_face(edge, curve2d, face, tolerance)?;
        }
        b.update_vertex_tol(&v1, tolerance)?;
        b.update_vertex_tol(&v2, tolerance)?;
        b.range_face(edge, face, u1, u2)?;
        if bt::same_range(edge) {
            b.same_range(edge, same_range)?;
        }
        if bt::same_parameter(edge) {
            b.same_parameter(edge, same_parameter)?;
        }
        Ok(true)
    }
}

/// `MakeEdgeOnCurve`: an edge with the curve in space of another one, and nothing else of it. Null: it has none.
fn make_edge_on_curve(source: &Edge) -> Result<Edge> {
    let (Some(curve), first, last) = ShapeAnalysisEdge::new().curve3d(source, false) else { return Ok(Edge::default()) };
    let (p1, p2) = (curve.value(first)?, curve.value(last)?);
    let edge = MakeEdge::curve_points_params(&curve, &p1, &p2, first, last)?.edge()?.clone();
    ShapeBuildEdge::new().set_range_3d(&edge, first, last);
    Ok(edge)
}
