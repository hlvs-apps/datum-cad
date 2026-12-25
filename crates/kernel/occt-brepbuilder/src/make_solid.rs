// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! BRepLib_MakeSolid / BRepBuilderAPI_MakeSolid (TKTopAlgo/BRepLib/BRepLib_MakeSolid.cxx): a solid from shells,
//! from the shells of a solid and more, or from the solids of a compsolid.

use crate::error::Result;
use occt_topo::brep::tool as bt;
use occt_topo::{Builder, CompSolid, Explorer, MapOfShape, Shape, ShapeEnum, Shell, Solid};

#[derive(Clone, Debug)]
pub struct MakeSolid {
    solid: Solid,
    deleted_faces: Vec<Shape>,
}

impl MakeSolid {
    /// MakeSolid(): an empty solid (done).
    pub fn new() -> MakeSolid {
        MakeSolid { solid: Builder.make_solid(), deleted_faces: Vec::new() }
    }
    /// MakeSolid(S1[, S2[, S3]]).
    pub fn from_shells(shells: &[Shell]) -> Result<MakeSolid> {
        let mut m = Self::new();
        for s in shells {
            m.add(s)?;
        }
        Ok(m)
    }
    /// MakeSolid(So[, S]): the shells of `so` (TopExp_Explorer order), then `s`.
    pub fn from_solid(so: &Solid, s: Option<&Shell>) -> Result<MakeSolid> {
        let m = Self::new();
        let mut ex = Explorer::find(so.as_shape(), ShapeEnum::Shell);
        while ex.more() {
            occt_parallel::tick();
            Builder.add(m.solid.as_shape(), ex.current())?;
            ex.next();
        }
        if let Some(s) = s {
            Builder.add(m.solid.as_shape(), s.as_shape())?;
        }
        Ok(m)
    }
    /// MakeSolid(S): the solids of a compsolid without the faces between them. The faces come in the order in which they
    /// are met; OCCT has them in the order of their addresses.
    pub fn from_compsolid(s: &CompSolid) -> Result<MakeSolid> {
        let mut m = Self::new();
        let mut faces = MapOfShape::new();
        for f in Explorer::find(s.as_shape(), ShapeEnum::Shell).flat_map(|shell| Explorer::find(&shell, ShapeEnum::Face)) {
            if !faces.add(&f) {
                faces.remove(&f);
                m.deleted_faces.push(f);
            }
        }
        let shell = Builder.make_shell();
        faces.iter().try_for_each(|f| Builder.add(shell.as_shape(), f))?;
        shell.as_shape().set_closed(bt::is_closed(shell.as_shape()));
        m.add(&shell)?;
        Ok(m)
    }
    /// The faces that `from_compsolid` has left out.
    pub fn deleted_faces(&self) -> &[Shape] {
        &self.deleted_faces
    }
    /// Add(S).
    pub fn add(&mut self, s: &Shell) -> Result<()> {
        Builder.add(self.solid.as_shape(), s.as_shape())?;
        Ok(())
    }
    pub fn solid(&self) -> &Solid {
        &self.solid
    }
    pub fn shape(&self) -> &Shape {
        self.solid.as_shape()
    }
}

impl Default for MakeSolid {
    fn default() -> Self {
        Self::new()
    }
}
