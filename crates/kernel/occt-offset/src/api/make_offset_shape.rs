// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! `BRepOffsetAPI_MakeOffsetShape.{hxx,cxx}`: a shell or solid parallel to a shape.
//!
//! Licensed under LGPL-2.1-only WITH OCCT-exception-1.0.

use occt_topo::Shape;

use crate::enums::{JoinType, OffsetAlgoKind, OffsetMode};
use crate::error::Result;
use crate::make_offset::MakeOffset;
use crate::make_simple_offset::MakeSimpleOffset;

/// `BRepOffsetAPI_MakeOffsetShape`. The base class `BRepBuilderAPI_MakeShape` is `shape`, `done` and `generated`.
pub struct MakeOffsetShape {
    pub(super) last_used_algo: OffsetAlgoKind,
    pub(super) offset_shape: MakeOffset,
    pub(super) simple_offset_shape: MakeSimpleOffset,
    pub(super) shape: Shape,
    pub(super) done: bool,
    pub(super) generated: Vec<Shape>,
}

impl Default for MakeOffsetShape {
    fn default() -> Self {
        Self::new()
    }
}

impl MakeOffsetShape {
    pub fn new() -> Self {
        Self {
            last_used_algo: OffsetAlgoKind::None,
            offset_shape: MakeOffset::new(),
            simple_offset_shape: MakeSimpleOffset::new(),
            shape: Shape::default(),
            done: false,
            generated: Vec::new(),
        }
    }

    /// `PerformBySimple`: moves each face and keeps the topology. Good for shapes whose faces are tangent to each
    /// other.
    pub fn perform_by_simple(&mut self, the_s: &Shape, the_offset_value: f64) -> Result<()> {
        self.done = false;
        self.last_used_algo = OffsetAlgoKind::Simple;
        self.simple_offset_shape.initialize(the_s, the_offset_value);
        self.simple_offset_shape.perform()?;
        if !self.simple_offset_shape.is_done() {
            return Ok(());
        }
        self.shape = self.simple_offset_shape.get_result_shape().clone();
        self.done = true;
        Ok(())
    }

    /// `PerformByJoin`. `offset` > 0 is outwards. `tol`: how close points count as one. `mode`: only Skin is made.
    /// `intersection`: all parallel faces are intersected with each other, not only neighbours. `self_inter` is not
    /// used by OCCT. `join`: what fills the gap at a convex edge. `remove_int_edges`: edges inside faces are removed.
    /// C++ defaults: Skin, false, false, Arc, false. Ask `is_done` afterwards; `make_offset().error()` says why not.
    pub fn perform_by_join(
        &mut self,
        s: &Shape,
        offset: f64,
        tol: f64,
        mode: OffsetMode,
        intersection: bool,
        self_inter: bool,
        join: JoinType,
        remove_int_edges: bool,
    ) -> Result<()> {
        self.done = false;
        self.last_used_algo = OffsetAlgoKind::Join;
        self.offset_shape.initialize(s, offset, tol, mode, intersection, self_inter, join, false, remove_int_edges);
        self.offset_shape.make_offset_shape()?;
        if !self.offset_shape.is_done() {
            return Ok(());
        }
        self.shape = self.offset_shape.shape().clone();
        self.done = true;
        Ok(())
    }

    /// The algorithm, for its history and its error.
    pub fn make_offset(&self) -> &MakeOffset {
        &self.offset_shape
    }

    /// The algorithm of `perform_by_simple`, for its error and its options. C++ has it as a protected member.
    pub fn make_simple_offset(&mut self) -> &mut MakeSimpleOffset {
        &mut self.simple_offset_shape
    }

    pub fn is_done(&self) -> bool {
        self.done
    }

    /// The result. It is only good when `is_done`.
    pub fn shape(&self) -> &Shape {
        &self.shape
    }

    /// What was made from the subshape `s`.
    pub fn generated(&mut self, s: &Shape) -> Result<&[Shape]> {
        self.generated = match self.last_used_algo {
            OffsetAlgoKind::Join => self.offset_shape.generated(s)?.to_vec(),
            OffsetAlgoKind::Simple => single(self.simple_offset_shape.generated(s)?, s),
            OffsetAlgoKind::None => Vec::new(),
        };
        Ok(&self.generated)
    }

    /// What became of the subshape `s`.
    pub fn modified(&mut self, s: &Shape) -> &[Shape] {
        self.generated = match self.last_used_algo {
            OffsetAlgoKind::Join => self.offset_shape.modified(s).to_vec(),
            OffsetAlgoKind::Simple => single(self.simple_offset_shape.modified(s), s),
            OffsetAlgoKind::None => Vec::new(),
        };
        &self.generated
    }

    pub fn is_deleted(&mut self, s: &Shape) -> Result<bool> {
        match self.last_used_algo {
            OffsetAlgoKind::Join => self.offset_shape.is_deleted(s),
            _ => Ok(false),
        }
    }

    pub fn get_join_type(&self) -> JoinType {
        self.offset_shape.get_join_type()
    }
}

/// The shape as a list, empty when it is null or `s` itself.
fn single(shape: Shape, s: &Shape) -> Vec<Shape> {
    if shape.is_null() || shape.is_same(s) {
        Vec::new()
    } else {
        vec![shape]
    }
}
