// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! `Draft_Modification_1.cxx`: the computation of `Draft_Modification`.

// The functions that are not ported do not read their arguments, and nobody calls some of them. This goes with the
// last.
#![allow(unused_variables, dead_code)]

use occt_geom::{GeomAdaptorCurve, GeomAdaptorSurface, HCurve, HSurface};
use occt_gp::{Ax1, Dir, Pln, Pnt};
use occt_topo::{Face, IndexedDataMapOfShape, Orientation, Shape, Vertex};

use super::{DraftModification, EdgeInfo, FaceInfo, VertexInfo};
use crate::error::{Error::NotImplemented, Result};

impl DraftModification {
    /// `Draft_Modification::InternalAdd`
    pub fn internal_add(
        &mut self,
        f: &Face,
        direction: &Dir,
        angle: f64,
        neutral_plane: &Pln,
        flag: bool,
    ) -> Result<bool> {
        Err(NotImplemented("Draft_Modification::InternalAdd"))
    }

    /// `Draft_Modification::Propagate`
    pub fn propagate(&mut self) -> Result<bool> {
        Err(NotImplemented("Draft_Modification::Propagate"))
    }

    /// `Draft_Modification::Perform`
    pub fn perform(&mut self) -> Result<()> {
        Err(NotImplemented("Draft_Modification::Perform"))
    }

    /// `Draft_Modification::NewSurface`: the tilted surface, or nothing when it cannot be computed. `new_surface` is
    /// the method of the base class.
    pub fn compute_new_surface(
        s: &HSurface,
        ori_s: Orientation,
        direction: &Dir,
        angle: f64,
        neutral_plane: &Pln,
    ) -> Result<Option<HSurface>> {
        Err(NotImplemented("Draft_Modification::NewSurface"))
    }

    /// `Draft_Modification::NewCurve`: the curve in which the surface `s` meets the neutral plane, or nothing.
    /// `new_curve` is the method of the base class; C++ does not read its argument `Flag`.
    pub fn compute_new_curve(
        c: &HCurve,
        s: &HSurface,
        ori_s: Orientation,
        direction: &Dir,
        angle: f64,
        neutral_plane: &Pln,
    ) -> Result<Option<HCurve>> {
        Err(NotImplemented("Draft_Modification::NewCurve"))
    }
}

/// `Choose`: the curve and the surface whose crossing is the new point.
pub fn choose(
    the_f_map: &IndexedDataMapOfShape<FaceInfo>,
    the_e_map: &mut IndexedDataMapOfShape<EdgeInfo>,
    vtx: &Vertex,
    vinf: &mut VertexInfo,
) -> Result<Option<(GeomAdaptorCurve, GeomAdaptorSurface)>> {
    Err(NotImplemented("Choose"))
}

/// `Parameter`: the parameter of the point on the curve, and `done`: 0, or when no point of the curve is nearest, the
/// end that is: -1 the first, 1 the last.
pub fn parameter(c: &HCurve, p: &Pnt) -> Result<(f64, i32)> {
    Err(NotImplemented("Parameter"))
}

/// `SmartParameter`
pub fn smart_parameter(
    einf: &mut EdgeInfo,
    edge_tol: f64,
    pnt: &Pnt,
    sign: i32,
    s1: &HSurface,
    s2: &HSurface,
) -> Result<f64> {
    Err(NotImplemented("SmartParameter"))
}

/// `Orientation`
pub fn orientation(s: &Shape, f: &Face) -> Result<Orientation> {
    Err(NotImplemented("Orientation"))
}

/// `FindRotation`: the axis and the angle of the rotation, or nothing when there is none.
pub fn find_rotation(
    pl: &Pln,
    oris: Orientation,
    direction: &Dir,
    angle: f64,
    neutral_plane: &Pln,
) -> Result<Option<(Ax1, f64)>> {
    Err(NotImplemented("FindRotation"))
}
