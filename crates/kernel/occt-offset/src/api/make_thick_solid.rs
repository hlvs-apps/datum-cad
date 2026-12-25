// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! `BRepOffsetAPI_MakeThickSolid.{hxx,cxx}`: a hollowed solid, or a solid from a shell with a thickness.
//!
//! Licensed under LGPL-2.1-only WITH OCCT-exception-1.0.

use occt_topo::{Face, Shape};

use super::make_offset_shape::MakeOffsetShape;
use crate::enums::{JoinType, OffsetAlgoKind, OffsetMode};
use crate::error::Result;
use crate::make_offset::MakeOffset;

/// `BRepOffsetAPI_MakeThickSolid`, a `MakeOffsetShape` that builds solids only.
pub struct MakeThickSolid {
    base: MakeOffsetShape,
}

impl Default for MakeThickSolid {
    fn default() -> Self {
        Self::new()
    }
}

impl MakeThickSolid {
    pub fn new() -> Self {
        let mut base = MakeOffsetShape::new();
        base.simple_offset_shape.set_build_solid_flag(true);
        Self { base }
    }

    /// `MakeThickSolidBySimple`: a solid between the shell and its parallel shell, which keeps the topology.
    pub fn make_thick_solid_by_simple(&mut self, the_s: &Shape, the_offset_value: f64) -> Result<()> {
        self.base.perform_by_simple(the_s, the_offset_value)
    }

    /// `MakeThickSolidByJoin`: the solid without `closing_faces`, with walls of the thickness `offset`, outwards when
    /// it is
    /// > 0. The other arguments are those of `MakeOffsetShape::perform_by_join`.
    pub fn make_thick_solid_by_join(
        &mut self,
        s: &Shape,
        closing_faces: &[Face],
        offset: f64,
        tol: f64,
        mode: OffsetMode,
        intersection: bool,
        self_inter: bool,
        join: JoinType,
        remove_int_edges: bool,
    ) -> Result<()> {
        let b = &mut self.base;
        b.done = false;
        b.last_used_algo = OffsetAlgoKind::Join;
        b.offset_shape.initialize(s, offset, tol, mode, intersection, self_inter, join, false, remove_int_edges);
        for f in closing_faces {
            b.offset_shape.add_face(f);
        }
        b.offset_shape.make_thick_solid()?;
        if !b.offset_shape.is_done() {
            return Ok(());
        }
        b.shape = b.offset_shape.shape().clone();
        b.done = true;
        Ok(())
    }

    /// The algorithm, for its history and its error.
    pub fn make_offset(&self) -> &MakeOffset {
        self.base.make_offset()
    }

    pub fn is_done(&self) -> bool {
        self.base.is_done()
    }

    /// The result. It is only good when `is_done`.
    pub fn shape(&self) -> &Shape {
        self.base.shape()
    }

    pub fn generated(&mut self, s: &Shape) -> Result<&[Shape]> {
        self.base.generated(s)
    }

    /// What became of the face `f`: the images of a closing face.
    pub fn modified(&mut self, f: &Shape) -> &[Shape] {
        let b = &mut self.base;
        b.generated.clear();
        let images = b.offset_shape.offset_faces_from_shapes();
        if b.last_used_algo == OffsetAlgoKind::Join && images.has_image(f) {
            if b.offset_shape.closing_faces().contains(f) {
                images.last_image(f, &mut b.generated);
                b.generated.iter_mut().for_each(Shape::reverse);
            }
        } else if b.last_used_algo == OffsetAlgoKind::Simple {
            let m = b.simple_offset_shape.modified(f);
            if !m.is_null() {
                b.generated.push(m);
            }
        }
        &b.generated
    }

    pub fn is_deleted(&mut self, s: &Shape) -> Result<bool> {
        self.base.is_deleted(s)
    }

    pub fn get_join_type(&self) -> JoinType {
        self.base.get_join_type()
    }
}
