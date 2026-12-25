// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! BRepBuilderAPI_ModifyShape, BRepBuilderAPI_Transform and BRepBuilderAPI_Copy.

use occt_gp::Trsf;
use occt_topo::{Location, Shape};

use super::modification::{CopyModification, TrsfModification, SCALE_PREC};
use super::modifier::Modifier;
use crate::{Error, Result};

/// BRepBuilderAPI_Transform(S, T, copyGeom, copyMesh): a location move when T is a rigid motion and no copy is asked,
/// otherwise BRepTools_Modifier with BRepTools_TrsfModification.
pub struct Transform {
    shape: Shape,
    done: bool,
    use_modif: bool,
    location: Location,
    modifier: Modifier,
}

impl Transform {
    /// Without the meshes.
    pub fn new(s: &Shape, t: &Trsf, copy_geom: bool) -> Result<Transform> {
        Self::with_mesh(s, t, copy_geom, false)
    }
    /// `copy_mesh`: whether a new shape has the meshes too, where a mere move is not enough.
    pub fn with_mesh(s: &Shape, t: &Trsf, copy_geom: bool, copy_mesh: bool) -> Result<Transform> {
        let use_modif = copy_geom || t.is_negative() || (t.scale_factor().abs() - 1.0).abs() > SCALE_PREC;
        if use_modif {
            if s.is_null() {
                return Err(Error::NullObject("BRepBuilderAPI_ModifyShape::DoModif"));
            }
            let mut modifier = Modifier::new(s);
            modifier.perform(&TrsfModification { trsf: *t, copy_mesh })?;
            let shape = if modifier.is_done() { modifier.modified_shape(s)?.clone() } else { Shape::default() };
            Ok(Transform { shape, done: modifier.is_done(), use_modif, location: Location::default(), modifier })
        } else {
            let location = Location::new(t);
            Ok(Transform { shape: s.moved(&location), done: true, use_modif, location, modifier: Modifier::default() })
        }
    }
    pub fn is_done(&self) -> bool {
        self.done
    }
    /// Shape() (StdFail_NotDone when not done).
    pub fn shape(&self) -> Result<&Shape> {
        if self.done {
            Ok(&self.shape)
        } else {
            Err(Error::NotDone("BRep_API: command not done"))
        }
    }
    /// ModifiedShape(S).
    pub fn modified_shape(&self, s: &Shape) -> Result<Shape> {
        if self.use_modif {
            Ok(self.modifier.modified_shape(s)?.clone())
        } else {
            Ok(s.moved(&self.location))
        }
    }
}

/// BRepBuilderAPI_Copy(S, copyGeom, copyMesh).
pub struct Copy {
    shape: Shape,
    done: bool,
    modifier: Modifier,
}

impl Copy {
    /// Without the meshes.
    pub fn new(s: &Shape, copy_geom: bool) -> Result<Copy> {
        Self::with_mesh(s, copy_geom, false)
    }
    pub fn with_mesh(s: &Shape, copy_geom: bool, copy_mesh: bool) -> Result<Copy> {
        if s.is_null() {
            return Err(Error::NullObject("BRepBuilderAPI_ModifyShape::DoModif"));
        }
        let mut modifier = Modifier::new(s);
        modifier.perform(&CopyModification { copy_geom, copy_mesh })?;
        let shape = if modifier.is_done() { modifier.modified_shape(s)?.clone() } else { Shape::default() };
        Ok(Copy { shape, done: modifier.is_done(), modifier })
    }
    pub fn is_done(&self) -> bool {
        self.done
    }
    pub fn shape(&self) -> Result<&Shape> {
        if self.done {
            Ok(&self.shape)
        } else {
            Err(Error::NotDone("BRep_API: command not done"))
        }
    }
    pub fn modified_shape(&self, s: &Shape) -> Result<Shape> {
        Ok(self.modifier.modified_shape(s)?.clone())
    }
}
