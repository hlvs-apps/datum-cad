// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
// Copyright (c) 1993-1999 Matra Datavision
// Copyright (c) 1999-2026 Open CASCADE SAS
//
// SPDX-License-Identifier: LGPL-2.1-only WITH OCCT-exception-1.0

//! `TopOpeBRepBuild_Merge.cxx`.

use occt_check::{Analyzer, Status};
use occt_topo::{Shape, State};

use crate::build::{Builder, EdgeBuilder, FaceBuilder, SolidBuilder};
use crate::ds::ListOfShapeOn1State;
use crate::error::{Error, Result};

impl Builder {
    /// `Merged(S, ToBuild)`: the shapes that `S` became.
    pub fn merged(&self, s: &Shape, to_build: State) -> &[Shape] {
        let m = match to_build {
            State::Out => &self.merged_out,
            State::In => &self.merged_in,
            State::On => &self.merged_on,
            State::Unknown => return &[],
        };
        m.seek(s).map_or(&[], |l| l.list_on_state())
    }

    pub fn change_merged(&mut self, s: &Shape, to_build: State) -> &mut Vec<Shape> {
        let m = match to_build {
            State::Out => &mut self.merged_out,
            State::In => &mut self.merged_in,
            State::On => &mut self.merged_on,
            State::Unknown => return &mut self.empty_shape_list,
        };
        let i = m.add(s, ListOfShapeOn1State::new());
        m.change_from_index(i).change_list_on_state()
    }

    /// `MergeSolid(S, ToBuild)`.
    pub fn merge_solid(&mut self, s: &Shape, to_build: State) -> Result<()> {
        self.merge_shapes(s, to_build, &Shape::default(), to_build)
    }
}

/// `CorrectEdgeOrientation`, TopOpeBRepBuild_Merge.cxx line 48.
pub(crate) fn correct_edge_orientation(a_wire: &mut Shape) -> Result<()> {
    Err(Error::NotImplemented("CorrectEdgeOrientation"))
}

/// `CorrectUnclosedWire`, TopOpeBRepBuild_Merge.cxx line 138.
pub(crate) fn correct_unclosed_wire(a_wire: &mut Shape) -> Result<()> {
    Err(Error::NotImplemented("CorrectUnclosedWire"))
}

impl Builder {
    /// `TopOpeBRepBuild_Builder::MergeShapes`, TopOpeBRepBuild_Merge.cxx line 173.
    pub fn merge_shapes(&mut self, s1: &Shape, to_build1: State, s2: &Shape, to_build2: State) -> Result<()> {
        Err(Error::NotImplemented("TopOpeBRepBuild_Builder::MergeShapes"))
    }

    /// `TopOpeBRepBuild_Builder::MakeSolids`, TopOpeBRepBuild_Merge.cxx line 373.
    pub fn make_solids(&mut self, sobu: &mut SolidBuilder, l: &mut Vec<Shape>) -> Result<()> {
        Err(Error::NotImplemented("TopOpeBRepBuild_Builder::MakeSolids"))
    }

    /// `TopOpeBRepBuild_Builder::MakeShells`, TopOpeBRepBuild_Merge.cxx line 408.
    pub fn make_shells(&mut self, sobu: &mut SolidBuilder, l: &mut Vec<Shape>) -> Result<()> {
        Err(Error::NotImplemented("TopOpeBRepBuild_Builder::MakeShells"))
    }

    /// `MakeFaces`: appends the faces of `fabu`, copies of `a_face` with its wires.
    pub fn make_faces(&mut self, a_face: &Shape, fabu: &mut FaceBuilder, l: &mut Vec<Shape>) -> Result<()> {
        let new_surface = self.data_structure.as_ref().and_then(|hds| hds.ds().new_surface(a_face));
        fabu.init_face();
        while fabu.more_face() {
            let mut new_face = Shape::default();
            self.build_tool.copy_face(a_face, &mut new_face)?;
            if let Some(su) = &new_surface {
                self.build_tool.update_surface(&new_face, su)?;
            }
            fabu.init_wire();
            while fabu.more_wire() {
                let mut new_wire = Shape::default();
                if fabu.is_old_wire()? {
                    new_wire = fabu.old_wire()?;
                } else {
                    self.build_tool.make_wire(&mut new_wire)?;
                    fabu.init_edge()?;
                    while fabu.more_edge() {
                        let e = fabu.edge()?;
                        if new_surface.is_some() {
                            self.build_tool.update_surface_of_edge(&e, a_face, &new_face)?;
                        }
                        self.build_tool.add_wire_edge(&mut new_wire, &e)?;
                        fabu.next_edge();
                    }
                    let bca = Analyzer::new(&new_wire, false)?;
                    if !bca.is_valid_shape()? {
                        new_wire.set_free(true);
                        correct_unclosed_wire(&mut new_wire)?;
                        // C++ asks the check made before the correction.
                        let bad = Status::BadOrientationOfSubshape;
                        if bca.result(&new_wire).is_some_and(|r| r.status().contains(&bad)) {
                            correct_edge_orientation(&mut new_wire)?;
                        }
                    }
                }
                self.build_tool.closed(&mut new_wire, true)?;
                self.build_tool.add_face_wire(&mut new_face, &new_wire)?;
                fabu.next_wire();
            }
            l.push(new_face);
            fabu.next_face();
        }
        Ok(())
    }

    /// `TopOpeBRepBuild_Builder::MakeEdges`, TopOpeBRepBuild_Merge.cxx line 515.
    pub fn make_edges(&mut self, an_edge: &Shape, edbu: &mut EdgeBuilder, l: &mut Vec<Shape>) -> Result<()> {
        Err(Error::NotImplemented("TopOpeBRepBuild_Builder::MakeEdges"))
    }
}
