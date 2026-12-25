// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! `BRepAlgo_FaceRestrictor.{hxx,cxx}`: the faces that a set of closed wires bounds on a surface.
//!
//! `perform` without the correction of orientations hands the wires to `TopOpeBRepBuild_WireToFace`, which is not
//! ported.

// The functions that are not ported do not read their arguments, and nobody calls some of them. This goes with the
// last.
#![allow(unused_variables, dead_code)]

use occt_classify::fclass2d::FClass2d;
use occt_geom::HSurface;
use occt_topo::{topods, DataMapOfShape, Edge, Face, Location, Orientation, Shape, Wire};

use crate::error::{Error::NotImplemented, Error::NoSuchObject, Result};

/// `BRepAlgo_FaceRestrictor`
#[derive(Default)]
pub struct FaceRestrictor {
    done: bool,
    mode_proj: bool,
    face: Face,
    wires: Vec<Shape>,
    faces: Vec<Shape>,
    correction: bool,
    key_is_in: DataMapOfShape<Vec<Shape>>,
    key_contains: DataMapOfShape<Vec<Shape>>,
}

impl FaceRestrictor {
    pub fn new() -> Self {
        Self::default()
    }

    /// The new faces get the surface of `f`. `proj`: a missing pcurve is projected onto it. `control_orientation`: the
    /// wires are turned so that the faces are finite and apart. C++ defaults: false, false.
    pub fn init(&mut self, f: &Face, proj: bool, control_orientation: bool) {
        self.face = f.clone();
        self.mode_proj = proj;
        self.correction = control_orientation;
    }

    /// Adds a closed wire. Its edges get a pcurve on the surface if they have none.
    pub fn add(&mut self, w: &Wire) {
        self.wires.push(w.as_shape().clone());
    }

    pub fn clear(&mut self) {
        self.wires.clear();
        self.faces.clear();
    }

    pub fn is_done(&self) -> bool {
        self.done
    }

    pub fn more(&self) -> bool {
        !self.faces.is_empty()
    }

    pub fn next(&mut self) {
        if self.more() {
            self.faces.remove(0);
        }
    }

    pub fn current(&self) -> Result<Face> {
        let f = self.faces.first().ok_or(NoSuchObject("BRepAlgo_FaceRestrictor::Current"))?;
        Ok(topods::face(f)?)
    }

    /// `BRepAlgo_FaceRestrictor::Perform`
    pub fn perform(&mut self) -> Result<()> {
        Err(NotImplemented("BRepAlgo_FaceRestrictor::Perform"))
    }

    /// `BRepAlgo_FaceRestrictor::PerformWithCorrection`
    pub fn perform_with_correction(&mut self) -> Result<()> {
        Err(NotImplemented("BRepAlgo_FaceRestrictor::PerformWithCorrection"))
    }
}

/// `ChangePCurve`: true when the edge has no pcurve to take.
pub fn change_pcurve(e: &Edge, s: &HSurface, l: &Location) -> Result<bool> {
    Err(NotImplemented("ChangePCurve"))
}

/// `ProjCurve3d`
pub fn proj_curve3d(e: &Edge, s: &HSurface, l: &Location) -> Result<bool> {
    Err(NotImplemented("ProjCurve3d"))
}

/// `IsClosed`
pub fn is_closed(w: &Wire) -> Result<bool> {
    Err(NotImplemented("IsClosed"))
}

/// `IsInside`
pub fn is_inside(wir: &Wire, f: &Face, fclass2d: &FClass2d) -> Result<bool> {
    Err(NotImplemented("IsInside"))
}

/// `Store`
pub fn store(
    w2: &Wire,
    w1: &Wire,
    key_is_in: &mut DataMapOfShape<Vec<Shape>>,
    key_contains: &mut DataMapOfShape<Vec<Shape>>,
) -> Result<()> {
    Err(NotImplemented("Store"))
}

/// `BuildFaceIn`
pub fn build_face_in(
    f: &Face,
    w: &Wire,
    key_contains: &mut DataMapOfShape<Vec<Shape>>,
    key_is_in: &mut DataMapOfShape<Vec<Shape>>,
    orientation: Orientation,
    faces: &mut Vec<Shape>,
) -> Result<()> {
    Err(NotImplemented("BuildFaceIn"))
}
