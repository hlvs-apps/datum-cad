// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! `BRepAlgo.cxx`: one edge or fewer edges from a wire, and wires of lines and arcs.
//!
//! The functions of the class `BRepAlgo` are free functions here. Those of `BRepAlgo_1.cxx` are in `brep_algo_1`.

// The functions that are not ported do not read their arguments, and nobody calls some of them. This goes with the
// last.
#![allow(unused_variables, dead_code)]

use occt_geom::geom2d::TrimmedCurve2d;
use occt_gp::Pnt2d;
use occt_topo::brep::Continuity;
use occt_topo::{Edge, Face, Wire};

use crate::error::{Error::NotImplemented, Result};

/// MINIMAL_TOLERANCE
pub const MINIMAL_TOLERANCE: f64 = 0.0001;

/// OrientedCurve: a curve and whether the wire runs through it backwards.
pub struct OrientedCurve {
    pub curve: TrimmedCurve2d,
    pub is_reverse: bool,
}

impl OrientedCurve {
    /// The point where the wire enters the curve, or leaves it (`is_end`).
    pub fn point(&self, is_end: bool) -> Result<Pnt2d> {
        Err(NotImplemented("OrientedCurve::Point"))
    }
}

/// `BRepAlgo::ConvertWire`
pub fn convert_wire(the_wire: &Wire, the_angle_tolerance: f64, the_face: &Face) -> Result<Wire> {
    Err(NotImplemented("BRepAlgo::ConvertWire"))
}

/// `BRepAlgo::ConvertFace`
pub fn convert_face(the_face: &Face, the_angle_tolerance: f64) -> Result<Face> {
    Err(NotImplemented("BRepAlgo::ConvertFace"))
}

/// `BRepAlgo::ConcatenateWire`: C++ default: `angular_tolerance` = 1.0e-4.
pub fn concatenate_wire(w: &Wire, option: Continuity, angular_tolerance: f64) -> Result<Wire> {
    Err(NotImplemented("BRepAlgo::ConcatenateWire"))
}

/// `BRepAlgo::ConcatenateWireC0`
pub fn concatenate_wire_c0(a_wire: &Wire) -> Result<Edge> {
    Err(NotImplemented("BRepAlgo::ConcatenateWireC0"))
}
