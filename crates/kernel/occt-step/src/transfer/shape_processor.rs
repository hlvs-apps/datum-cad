// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! `XSAlgo_ShapeProcessor` and `DE_ShapeFixParameters`: the healing of shapes after reading and before writing.
//!
//! It is to call the crate `occt-shapeprocess`, which is ported beside this one.
#![allow(unused_variables, dead_code)] // Until the functions are ported.

use super::{FinderProcess, TransientProcess};
use crate::error::{Result, StepError};
use occt_topo::{Edge, Face, Shape, ShapeEnum};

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
#[derive(Clone, Debug, Default)]
pub struct ShapeProcessor {
    pub parameters: ShapeFixParameters,
}

impl ShapeProcessor {
    /// Heals a shape, with the tolerance and the largest tolerance of the file in [`ShapeProcessor::parameters`]. The new
    /// shapes of old ones are kept for [`ShapeProcessor::merge_transfer_info`].
    pub fn process_shape(&mut self, shape: &Shape, operations: ShapeOperations) -> Result<Shape> {
        Err(StepError::NotImplemented("XSAlgo_ShapeProcessor::ProcessShape"))
    }

    /// Puts the healed shapes into the results of the entities from place `first` on.
    pub fn merge_transfer_info(&self, tp: &mut TransientProcess, first: usize) -> Result<()> {
        Err(StepError::NotImplemented("XSAlgo_ShapeProcessor::MergeTransferInfo(Transfer_TransientProcess)"))
    }

    /// Gives the original shapes the entities of the healed ones.
    pub fn merge_transfer_info_written(&self, fp: &mut FinderProcess) -> Result<()> {
        Err(StepError::NotImplemented("XSAlgo_ShapeProcessor::MergeTransferInfo(Transfer_FinderProcess)"))
    }

    /// Whether the curve of an edge on a face fits its curve in space and its vertices.
    pub fn check_pcurve(edge: &Edge, face: &Face, precision: f64, is_seam: bool) -> Result<bool> {
        Err(StepError::NotImplemented("XSAlgo_ShapeProcessor::CheckPCurve"))
    }
}
