// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
// Copyright (c) 1993-1999 Matra Datavision
// Copyright (c) 1999-2026 Open CASCADE SAS
//
// SPDX-License-Identifier: LGPL-2.1-only WITH OCCT-exception-1.0

//! `TopOpeBRepBuild_ShellFaceClassifier.{hxx,cxx}`.

use occt_brepadaptor::BRepAdaptorSurface;
use occt_gp::{precision, Pnt};
use occt_topo::brep::tool as bt;
use occt_topo::{topods, Builder, Explorer, IndexedDataMapOfShape, Shape, ShapeEnum, Shell, State};

use super::composite_compare;
use crate::build::{BlockBuilder, CompositeClassifier, HLoop, LoopClassifier};
use crate::error::{Error, Result};
use crate::tool::SolidClassifier;

/// Classifies shells and blocks of faces in space.
pub struct ShellFaceClassifier<'a> {
    block_builder: &'a BlockBuilder,
    first_compare: bool,
    point3d: Pnt,
    shell: Shell,
    solid_classifier: SolidClassifier,
    face_shell_map: IndexedDataMapOfShape<Shape>,
}

impl LoopClassifier for ShellFaceClassifier<'_> {
    fn compare(&mut self, l1: &HLoop, l2: &HLoop) -> Result<State> {
        composite_compare(self, l1, l2)
    }
}

impl CompositeClassifier for ShellFaceClassifier<'_> {
    fn block_builder(&self) -> &BlockBuilder {
        self.block_builder
    }

    /// `CompareShapes(B1, B2)`: the state of the shell `b1` in the shell `b2`.
    fn compare_shapes(&mut self, b1: &Shape, b2: &Shape) -> Result<State> {
        self.reset_shape(b1)?;
        self.shell = topods::shell(b2)?;
        self.solid_classifier.load_shell(&self.shell)?;
        self.state()
    }

    /// `CompareElementToShape(F, SHE)`: the state of the face `f` in the shell `she`.
    fn compare_element_to_shape(&mut self, f: &Shape, she: &Shape) -> Result<State> {
        self.reset_element(f)?;
        self.shell = topods::shell(she)?;
        self.solid_classifier.load_shell(&self.shell)?;
        self.state()
    }

    /// `ResetShape(SHE)`: takes the point to classify from the first face of the shell.
    fn reset_shape(&mut self, she: &Shape) -> Result<()> {
        let ex = Explorer::find(she, ShapeEnum::Face);
        if !ex.more() {
            return Err(Error::NoSuchObject("TopOpeBRepBuild_ShellFaceClassifier::ResetShape"));
        }
        self.reset_element(ex.current())
    }

    /// `ResetElement(F)`: takes the point to classify from the face: its first vertex, or its middle.
    fn reset_element(&mut self, f: &Shape) -> Result<()> {
        self.first_compare = true;
        let ex = Explorer::find(f, ShapeEnum::Vertex);
        self.point3d = if ex.more() {
            bt::pnt(&topods::vertex(ex.current())?)
        } else if f.shape_type() == ShapeEnum::Face {
            let bas = BRepAdaptorSurface::new(&topods::face(f)?, true)?;
            bas.d0(
                0.5 * (bas.first_u_parameter() + bas.last_u_parameter()),
                0.5 * (bas.first_v_parameter() + bas.last_v_parameter()),
            )?
        } else {
            Pnt::default()
        };
        Ok(())
    }

    /// `CompareElement(F)`: adds the face to the shell of its block. The first face stands for the block: `false` when
    /// the block has a shell already.
    fn compare_element(&mut self, f: &Shape) -> Result<bool> {
        let mut more = true;
        if self.first_compare {
            if let Some(she) = self.face_shell_map.seek(f) {
                self.shell = topods::shell(she)?;
                more = false;
            } else {
                self.shell = Builder.make_shell();
                Builder.add(&self.shell, f)?;
                self.face_shell_map.add(f, self.shell.as_shape().clone());
            }
            self.first_compare = false;
        } else {
            Builder.add(&self.shell, f)?;
        }
        Ok(more)
    }

    /// `State()`: that of the point in the shell.
    fn state(&mut self) -> Result<State> {
        self.solid_classifier.classify_in_shell(&self.shell, &self.point3d, precision::confusion())
    }
}

impl<'a> ShellFaceClassifier<'a> {
    /// `TopOpeBRepBuild_ShellFaceClassifier(BB)`.
    pub fn new(bb: &'a BlockBuilder) -> Self {
        Self {
            block_builder: bb,
            first_compare: false,
            point3d: Pnt::default(),
            shell: Shell::default(),
            solid_classifier: SolidClassifier::new(),
            face_shell_map: IndexedDataMapOfShape::new(),
        }
    }

    pub fn clear(&mut self) {
        self.solid_classifier.clear();
        self.face_shell_map.clear();
    }
}
