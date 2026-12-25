// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! `BRepOffsetAPI_DraftAngle.{hxx,cxx}`: tilts faces of a shape for pulling it out of a mould.

// The functions that are not ported do not read their arguments, and nobody calls some of them. This goes with the
// last.
#![allow(unused_variables, dead_code)]

use occt_brepbuilder2::modifier::{Modification, Modifier};
use occt_brepbuilder2::reshape::ReShape;
use occt_gp::{Dir, Pln};
use occt_topo::{Face, Shape, ShapeEnum};

use crate::draft::{DraftErrorStatus, DraftModification};
use crate::error::{Error, Error::NotImplemented, Result};
use crate::shape_maps::DataMapOfShapeShape;

/// `BRepOffsetAPI_DraftAngle`. The base class `BRepBuilderAPI_ModifyShape` is `initial_shape`, `modifier`,
/// `modification`, `shape`, `done` and `generated`.
#[derive(Default)]
pub struct DraftAngle {
    initial_shape: Shape,
    modifier: Option<Modifier>,
    modification: Option<DraftModification>,
    shape: Shape,
    done: bool,
    generated: Vec<Shape>,
    vtx_to_replace: DataMapOfShapeShape,
    subs: ReShape,
}

impl DraftAngle {
    /// Without a shape: `init` has to follow.
    pub fn empty() -> Self {
        Self::default()
    }

    pub fn new(s: &Shape) -> Self {
        Self {
            initial_shape: s.clone(),
            modification: Some(DraftModification::new(s)),
            ..Self::default()
        }
    }

    /// Removes all faces.
    pub fn clear(&mut self) {
        if let Some(m) = &mut self.modification {
            m.clear();
        }
    }

    pub fn init(&mut self, s: &Shape) {
        self.initial_shape = s.clone();
        self.done = false;
        match &mut self.modification {
            Some(m) => m.init(s),
            None => self.modification = Some(DraftModification::new(s)),
        }
    }

    fn draft(&self) -> Result<&DraftModification> {
        self.modification.as_ref().ok_or(Error::NullObject("BRepOffsetAPI_DraftAngle: initial shape is not set"))
    }

    fn draft_mut(&mut self) -> Result<&mut DraftModification> {
        self.modification.as_mut().ok_or(Error::NullObject("BRepOffsetAPI_DraftAngle: initial shape is not set"))
    }

    /// Adds the face `f` and the faces tangent to it: `d` is the direction of pulling, `angle` the draft angle in
    /// radians;
    /// where the face meets `plane` it keeps its place. An angle up to 1.0e-4 does nothing. C++ default: `flag` = true.
    /// Ask `add_done` afterwards.
    pub fn add(&mut self, f: &Face, d: &Dir, angle: f64, plane: &Pln, flag: bool) -> Result<()> {
        if angle.abs() <= 1.0e-4 {
            return Ok(());
        }
        self.draft_mut()?.add(f, d, angle, plane, flag)?;
        Ok(())
    }

    /// Whether all faces could be added. If not, remove the face `problematic_shape` belongs to.
    pub fn add_done(&self) -> Result<bool> {
        Ok(self.draft()?.problematic_shape().is_null())
    }

    /// Removes the face `f` and those that were added with it.
    pub fn remove(&mut self, f: &Face) -> Result<()> {
        self.draft_mut()?.remove(f)
    }

    /// The face, edge or vertex that could not be computed.
    pub fn problematic_shape(&self) -> Result<&Shape> {
        Ok(self.draft()?.problematic_shape())
    }

    pub fn status(&self) -> Result<DraftErrorStatus> {
        Ok(self.draft()?.error())
    }

    /// All faces that were added with `f`.
    pub fn connected_faces(&mut self, f: &Face) -> Result<&[Shape]> {
        self.draft_mut()?.connected_faces(f)
    }

    /// All faces that were added.
    pub fn modified_faces(&mut self) -> Result<&[Shape]> {
        self.draft_mut()?.modified_faces()
    }

    pub fn is_done(&self) -> bool {
        self.done
    }

    /// The result.
    pub fn shape(&self) -> Result<&Shape> {
        if self.done {
            Ok(&self.shape)
        } else {
            Err(Error::NotDone("BRepOffsetAPI_DraftAngle::Shape"))
        }
    }

    /// The new face made from the tilted face `s`.
    pub fn generated(&mut self, s: &Shape) -> Result<&[Shape]> {
        self.generated.clear();
        if s.shape_type() == ShapeEnum::Face && self.has_new_surface(s)? {
            self.generated = vec![self.modified_shape(s)?];
        }
        Ok(&self.generated)
    }

    /// What became of the face `s`, which was not tilted itself.
    pub fn modified(&mut self, s: &Shape) -> Result<&[Shape]> {
        self.generated.clear();
        if s.shape_type() == ShapeEnum::Face && !self.has_new_surface(s)? {
            let m = self.modified_shape(s)?;
            if !m.is_same(s) {
                self.generated = vec![m];
            }
        }
        Ok(&self.generated)
    }

    fn has_new_surface(&self, s: &Shape) -> Result<bool> {
        Ok(self.draft()?.new_surface(&occt_topo::topods::face(s)?)?.is_some())
    }

    /// What became of the subshape `s`.
    pub fn modified_shape(&self, s: &Shape) -> Result<Shape> {
        if s.shape_type() == ShapeEnum::Vertex {
            if let Some(v) = self.vtx_to_replace.seek(s) {
                return Ok(v.clone());
            }
        }
        let modifier = self.modifier.as_ref().ok_or(Error::NotDone("BRepOffsetAPI_DraftAngle::ModifiedShape"))?;
        let ns = modifier.modified_shape(s)?;
        Ok(if self.vtx_to_replace.is_empty() { ns.clone() } else { self.subs.value(ns) })
    }

    /// `BRepOffsetAPI_DraftAngle::Build`. Ask `is_done` and `status` afterwards.
    pub fn build(&mut self) -> Result<()> {
        self.draft_mut()?.perform()?;
        if !self.draft()?.is_done() {
            self.done = false;
            return Ok(());
        }
        // BRepBuilderAPI_ModifyShape::DoModif: nothing to do when it is done already.
        if !self.done {
            let mut modifier = Modifier::new(&self.initial_shape);
            modifier.perform(self.draft()?)?;
            self.done = modifier.is_done();
            if self.done {
                self.shape = modifier.modified_shape(&self.initial_shape)?.clone();
            }
            self.modifier = Some(modifier);
        }
        self.correct_wires()?;
        self.correct_vertex_tol()
    }

    /// `BRepOffsetAPI_DraftAngle::CorrectWires`: repairs wires that cross themselves after the faces moved.
    pub fn correct_wires(&mut self) -> Result<()> {
        Err(NotImplemented("BRepOffsetAPI_DraftAngle::CorrectWires"))
    }

    /// `BRepOffsetAPI_DraftAngle::CorrectVertexTol`: raises the tolerance of the vertices so that they cover the ends
    /// of their edges.
    pub fn correct_vertex_tol(&mut self) -> Result<()> {
        Err(NotImplemented("BRepOffsetAPI_DraftAngle::CorrectVertexTol"))
    }
}
